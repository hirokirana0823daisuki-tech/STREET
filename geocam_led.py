#!/usr/bin/env python3
import csv
import datetime
import json
import os
import re
import select
import shutil
import subprocess
import threading
import time
from queue import Queue, Empty
from gpiozero import Button, LED

# =====================
# 
# =====================
GEOCAM_DIR = "/home/pi/geocam2"
OUTPUT_DIR = os.path.join(GEOCAM_DIR, "photos")

RECORD_INFO_DIR = os.path.join(GEOCAM_DIR, "record_info")
DEVICE_ID_PATH = os.path.join(GEOCAM_DIR, "device_id.txt")

DEVICE_ID_PATTERN = re.compile(r"^STREET\d{2,3}$")

BUTTON_GPIO = 17
GREEN_LED_GPIO = 23
RED_LED_GPIO = 24

BOUNCE_SEC = 0.05
HOLD_TIME_SEC = 1.5
FIX_MAX_AGE_SEC = 5.0
CAPTURE_TIMEOUT_MS = 1200
CAMERA_WATCHDOG_SEC = 5
GPS_INITIAL_GRACE_SEC = 15
GPS_LOST_GRACE_SEC = 30
GPS_WARNING_BLINK_SEC = 1.0
GPS_DEVICE = "/dev/ttyUSB0"
GPS_RECONNECT_COOLDOWN_SEC = 10
GPS_RECONNECT_TIMEOUT_SEC = 3
SHUTTER_US = 2000
GAIN = 12

GPX_CREATOR = "Kikimap - http://www.kikimap.org"
GPX_XMLNS = "http://www.topografix.com/GPX/1/0"

JST = datetime.timezone(datetime.timedelta(hours=9))
UTC = datetime.timezone.utc


def log(msg: str):
    print(msg, flush=True)


# =====================
# GPS 
# =====================
class GPSCache:
    def __init__(self):
        self._lock = threading.Lock()
        self._last_fix = None
        self._last_fix_time = 0.0
        self._last_valid_fix = None

    def update(self, fix: dict):
        with self._lock:
            self._last_fix = fix
            self._last_fix_time = time.time()

            mode = fix.get("mode", 0)
            lat = fix.get("lat")
            lon = fix.get("lon")
            if mode >= 2 and isinstance(lat, (int, float)) and isinstance(lon, (int, float)):
                self._last_valid_fix = fix

    def get_recent_fix(self):
        with self._lock:
            if not self._last_fix:
	                return None
            if (time.time() - self._last_fix_time) <= FIX_MAX_AGE_SEC:
                return self._last_fix
            return None

    def get_last_valid_fix(self):
        with self._lock:
            return self._last_valid_fix

    def has_recent_valid_fix(self) -> bool:
        fix = self.get_recent_fix()
        if not fix:
            return False
        mode = fix.get("mode", 0)
        lat = fix.get("lat")
        lon = fix.get("lon")
        return (
            mode >= 2
            and isinstance(lat, (int, float))
            and isinstance(lon, (int, float))
        )


def pick_camera_command() -> str:
    for cmd in ("rpicam-still", "libcamera-still"):
        if shutil.which(cmd):
            return cmd
    raise RuntimeError("rpicam-still / libcamera-still ")


# =====================
# GPS 
# =====================
def gps_reader_thread(cache: GPSCache, stop_evt: threading.Event):
    while not stop_evt.is_set():
        p = None
        try:
            p = subprocess.Popen(
                ["gpspipe", "-w"],
                stdout=subprocess.PIPE,
                stderr=subprocess.DEVNULL,
                text=True,
                bufsize=1,
                universal_newlines=True,
            )

            assert p.stdout is not None
            log("[GPS] gpspipe started")

            while not stop_evt.is_set():
                if p.poll() is not None:
                    log("[GPS][WARN] gpspipe stopped")
                    break

                r, _, _ = select.select([p.stdout], [], [], 0.2)
                if not r:
                    continue

                latest_tpv = None

                while True:
                    line = p.stdout.readline()
                    if not line:
                        break

                    try:
                        obj = json.loads(line)
                    except json.JSONDecodeError:
                        continue

                    if obj.get("class") != "TPV":
                        continue

                    mode = obj.get("mode", 0)
                    lat = obj.get("lat")
                    lon = obj.get("lon")

                    if (
                        mode >= 2
                        and isinstance(lat, (int, float))
                        and isinstance(lon, (int, float))
                    ):
                        latest_tpv = obj

                    r2, _, _ = select.select([p.stdout], [], [], 0)
                    if not r2:
                        break

                if latest_tpv:
                    cache.update(latest_tpv)

        except Exception as e:
            log(f"[GPS][WARN] gpspipe error: {e}")

        finally:
            if p is not None:
                try:
                    p.terminate()
                    p.wait(timeout=1)
                except Exception:
                    try:
                        p.kill()
                    except Exception:
                        pass

        if not stop_evt.is_set():
            log("[GPS] retry gpspipe in 2 sec")
            time.sleep(2)


# =====================
# 
# =====================
def get_fix_direct_from_gpspipe(timeout_sec=2.0, n_lines=120):
    gpspipe = shutil.which("gpspipe")
    if not gpspipe:
        return None
    try:
        p = subprocess.run(
            [gpspipe, "-w", "-n", str(n_lines)],
            stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL,
            text=True,
            timeout=timeout_sec,
        )
    except Exception:
        return None

    latest = None
    for line in p.stdout.splitlines():
        line = line.strip()
        if not line:
            continue
        try:
            obj = json.loads(line)
        except json.JSONDecodeError:
            continue
        if obj.get("class") != "TPV":
            continue
        mode = obj.get("mode", 0)
        lat = obj.get("lat")
        lon = obj.get("lon")
        if mode >= 2 and isinstance(lat, (int, float)) and isinstance(lon, (int, float)):
            latest = obj
    return latest


def get_fix_for_capture(cache: GPSCache):
    fx = cache.get_recent_fix()
    if fx:
        return fx
    fx2 = get_fix_direct_from_gpspipe(timeout_sec=1.0, n_lines=40)
    if fx2:
        return fx2
    return cache.get_last_valid_fix()


def exiftool_geotag(jpeg_path: str, fix: dict):
    lat = float(fix["lat"])
    lon = float(fix["lon"])
    lat_ref = "N" if lat >= 0 else "S"
    lon_ref = "E" if lon >= 0 else "W"
    args = [
        "exiftool",
        "-overwrite_original",
        "-n",
        f"-GPSLatitude={abs(lat)}",
        f"-GPSLatitudeRef={lat_ref}",
        f"-GPSLongitude={abs(lon)}",
        f"-GPSLongitudeRef={lon_ref}",
        jpeg_path,
    ]
    subprocess.run(args, check=True)


# =====================
# 
# =====================
class SessionManager:
    def __init__(self, base_dir: str):
        self.base_dir = base_dir
        self._lock = threading.Lock()
        self._session_dir = None
        self._session_name = None

    def start(self, session_name: str) -> str:
        session_dir = os.path.join(self.base_dir, session_name)
        os.makedirs(session_dir, exist_ok=True)
        with self._lock:
            self._session_dir = session_dir
            self._session_name = session_name
        return session_dir
    def end(self):
        with self._lock:
            self._session_dir = None
            self._session_name = None

    def current_dir(self) -> str:
        with self._lock:
            return self._session_dir or self.base_dir

    def current_session_name(self):
        with self._lock:
            return self._session_name

    def in_session(self) -> bool:
        with self._lock:
            return self._session_dir is not None and self._session_name is not None


# =====================
# GPX CSVGPX
# =====================
def _ts17_to_dt_utc(ts17: str) -> datetime.datetime:
    dt_local = datetime.datetime.strptime(ts17[:14], "%Y%m%d%H%M%S")
    ms = int(ts17[14:17])
    dt_local = dt_local.replace(microsecond=ms * 1000, tzinfo=JST)
    return dt_local.astimezone(UTC)


def _dt_to_iso_z(dt: datetime.datetime, with_ms: bool) -> str:
    if with_ms:
        return dt.strftime("%Y-%m-%dT%H:%M:%S.") + f"{dt.microsecond//1000:03d}Z"
    return dt.strftime("%Y-%m-%dT%H:%M:%SZ")


def generate_gpx_from_csv(csv_path: str, gpx_path: str, session_name: str):
    points = []
    minlat = minlon = None
    maxlat = maxlon = None
    last_dt_utc = None

    last_good_lat = None
    last_good_lon = None

    with open(csv_path, "r", encoding="utf-8") as f:
        for line in f:
            line = line.strip()
            if not line:
                continue
            parts = line.split(",")
            if len(parts) < 3:
                continue

            ts17 = parts[0].strip()
            lat_s = (parts[1].strip() if len(parts) > 1 else "")
            lon_s = (parts[2].strip() if len(parts) > 2 else "")

            dt_utc = _ts17_to_dt_utc(ts17)
            last_dt_utc = dt_utc

            lat = lon = None
            if lat_s and lon_s:
                try:
                    lat = float(lat_s)
                    lon = float(lon_s)
                    last_good_lat, last_good_lon = lat, lon
                except ValueError:
                    lat = lon = None

            if lat is None or lon is None:
                if last_good_lat is None or last_good_lon is None:
                    continue
                lat, lon = last_good_lat, last_good_lon

            minlat = lat if minlat is None else min(minlat, lat)
            maxlat = lat if maxlat is None else max(maxlat, lat)
            minlon = lon if minlon is None else min(minlon, lon)
            maxlon = lon if maxlon is None else max(maxlon, lon)

            points.append((lat, lon, dt_utc))

    if len(points) == 1:
        lat, lon, dt_utc = points[0]
        points.append((lat, lon, dt_utc + datetime.timedelta(seconds=1)))
        minlat = maxlat = lat
        minlon = maxlon = lon

    if not points:
        now_utc = datetime.datetime.now(UTC)
        minlat = maxlat = 0.0
        minlon = maxlon = 0.0
        last_dt_utc = now_utc

    yymmdd = session_name[5:11]
    trk_name = f"{yymmdd}_001"
    trk_desc = "Kikimap iOS tracklog data"
    gpx_time = _dt_to_iso_z(last_dt_utc or datetime.datetime.now(UTC), with_ms=True)

    parts_out = []
    parts_out.append('<?xml version="1.0" encoding="UTF-8"?>')
    parts_out.append(f'<gpx version="1.0" creator="{GPX_CREATOR}" xmlns="{GPX_XMLNS}">')
    parts_out.append(f"<time>{gpx_time}</time>")
    parts_out.append(
        f'<bounds minlat="{(minlat or 0.0):.8f}" minlon="{(minlon or 0.0):.8f}" '
        f'maxlat="{(maxlat or 0.0):.8f}" maxlon="{(maxlon or 0.0):.8f}"/>'
    )
    parts_out.append("<trk>")
    parts_out.append(f"<name>{trk_name}</name>")
    parts_out.append(f"<desc>{trk_desc}</desc>")
    parts_out.append("<trkseg>")

    for idx, (lat, lon, dt_utc) in enumerate(points, start=1):
        t_sec = _dt_to_iso_z(dt_utc.replace(microsecond=0), with_ms=False)
        pt_name = f"{trk_name}-{idx}"
        parts_out.append(
            f'<trkpt lat="{lat:.8f}" lon="{lon:.8f}">'
            f"<ele></ele><time>{t_sec}</time><speed></speed><name>{pt_name}</name>"
            f"</trkpt>"
        )

    parts_out.append("</trkseg></trk></gpx>")
    with open(gpx_path, "w", encoding="utf-8") as g:
        g.write("".join(parts_out))


# =====================
# KGMindex.txtUTCZ
# =====================
def write_kgm_index(session_dir: str, start_dt_jst: datetime.datetime, end_dt_jst: datetime.datetime, track_name: str):
    index_path = os.path.join(session_dir, "KGMindex.txt")

    #  UTC Z
    start_utc = start_dt_jst.astimezone(UTC)
    end_utc = end_dt_jst.astimezone(UTC)

    start_s = start_utc.strftime("%Y/%m/%d %H:%M:%S")
    end_s = end_utc.strftime("%Y/%m/%d %H:%M:%S")

    with open(index_path, "w", encoding="utf-8") as f:
        f.write(f"{start_s},{end_s},{track_name}\n")

# =====================
# GPKG KGM3
# =====================
def create_gpkg_from_gpx(session_dir: str, session_name: str, gpx_path: str):
    ogr2ogr = shutil.which("ogr2ogr")
    ogrinfo = shutil.which("ogrinfo")
    if not ogr2ogr or not ogrinfo:
        log("[GPKG][WARN] ogr2ogr/ogrinfo sudo apt-get install -y gdal-bin")
        return

    gpkg_path = os.path.join(session_dir, f"{session_name}.gpkg")

    #  tracks/track_points 
    if os.path.exists(gpkg_path):
        os.remove(gpkg_path)

    # tracks -> *_tracklog
    cmd1 = [
        ogr2ogr,
        "-f", "GPKG",
        gpkg_path,
        gpx_path,
        "tracks",
        "-nln", f"{session_name}_tracklog",
        "-nlt", "MULTILINESTRING",
        "-a_srs", "EPSG:4326",
        "-lco", "GEOMETRY_NAME=geom",
        "-lco", "SPATIAL_INDEX=YES",
    ]
    subprocess.run(cmd1, check=True)

    # track_points -> *_trackpoints
    cmd2 = [
        ogr2ogr,
        "-f", "GPKG",
        "-update",
        gpkg_path,
        gpx_path,
        "track_points",
        "-nln", f"{session_name}_trackpoints",
        "-nlt", "POINT",
        "-a_srs", "EPSG:4326",
        "-lco", "GEOMETRY_NAME=geom",
        "-lco", "SPATIAL_INDEX=YES",
    ]
    subprocess.run(cmd2, check=True)

    log(f"[GPKG] created (KGM-only layers): {gpkg_path}")


# =====================
# photopoints
#  - pic_id / pic_filename / memo_text / shoot_time
#  - shoot_time  JST  "YYYY:MM:DD HH:MM:SS"
# =====================
def _shoot_time_jst_from_filename(pic_filename: str) -> str:
    """
    KGMYYYYMMDDhhmmss.jpg -> JST  "YYYY:MM:DD HH:MM:SS"
    """
    m = re.match(r"^KGM(\d{14})\.jpg$", pic_filename, re.IGNORECASE)
    if not m:
        return ""
    s = m.group(1)
    return f"{s[0:4]}:{s[4:6]}:{s[6:8]} {s[8:10]}:{s[10:12]}:{s[12:14]}"


def create_photopoints_from_csv(session_dir: str, session_name: str, csv_path: str):
    ogr2ogr = shutil.which("ogr2ogr")
    ogrinfo = shutil.which("ogrinfo")
    if not ogr2ogr or not ogrinfo:
        log("[PHOTOPTS][WARN] ogr2ogr/ogrinfo sudo apt-get install -y gdal-bin")
        return

    gpkg_path = os.path.join(session_dir, f"{session_name}.gpkg")
    layer_name = f"{session_name}_photopoints"
    tmp_csv = os.path.join(session_dir, f"{layer_name}_tmp.csv")

    rows = []
    with open(csv_path, "r", encoding="utf-8") as f:
        for line in f:
            line = line.strip()
            if not line:
                continue

            parts = line.split(",")
            if len(parts) < 4:
                continue

            lat_s = parts[1].strip()
            lon_s = parts[2].strip()
            path = parts[3].strip()

            if not path or not lat_s or not lon_s:
                continue
            try:
                lat = float(lat_s)
                lon = float(lon_s)
            except ValueError:
                continue

            pic_filename = os.path.basename(path)
            shoot_time = _shoot_time_jst_from_filename(pic_filename)
            if not shoot_time:
                continue

            wkt = f"POINT({lon:.8f} {lat:.8f})"
            rows.append((wkt, pic_filename, shoot_time))

    if not rows:
        log("[PHOTOPTS] no photo rows -> skip")
        return

    with open(tmp_csv, "w", encoding="utf-8") as w:
        w.write("wkt,pic_id,pic_filename,memo_text,shoot_time\n")
        for i, (wkt, pic_filename, shoot_time) in enumerate(rows):
            w.write(f'{wkt},{i},{pic_filename},,{shoot_time}\n')

    cmd = [
        ogr2ogr,
        "-f", "GPKG",
        "-update",
        "-overwrite",
        gpkg_path,
        tmp_csv,
        "-nln", layer_name,
        "-nlt", "POINT",
        "-a_srs", "EPSG:4326",
        "-lco", "GEOMETRY_NAME=geom",
        "-lco", "SPATIAL_INDEX=YES",
        "-oo", "SEPARATOR=COMMA",
        "-oo", "HEADERS=YES",
        "-oo", "GEOM_POSSIBLE_NAMES=wkt",
        "-oo", "KEEP_GEOM_COLUMNS=NO",
    ]
    subprocess.run(cmd, check=True)
    log(f"[PHOTOPTS] ogr2ogr created: {layer_name} rows={len(rows)}")

    p = subprocess.run(
        [ogrinfo, "-al", "-so", gpkg_path, layer_name],
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True
    )
    log(p.stdout)
    
# =====================
# Record information
# ??????
# photos/ ???????????
# =====================
class RecordInfoManager:
    FIELDS = [
        "folder",
        "device_id",
        "start_time",
        "end_time",
        "photo_count",
        "gps_status",
        "status",
        "memo",
    ]

    def __init__(self, info_dir: str, device_id_path: str):
        self.info_dir = info_dir
        self.device_id_path = device_id_path

        self.csv_path = os.path.join(info_dir, "records.csv")
        self.readme_path = os.path.join(info_dir, "README.txt")
        self.active_path = os.path.join(
            info_dir,
            "active_session.json"
        )

        self._lock = threading.Lock()

        os.makedirs(self.info_dir, exist_ok=True)

        self.device_id = self._load_device_id()

        # ????????????????????
        self._recover_interrupted_session()

    def _load_device_id(self) -> str:
        try:
            with open(
                self.device_id_path,
                "r",
                encoding="utf-8"
            ) as f:
                device_id = f.read().strip()

        except FileNotFoundError:
            log(
                "[RECORD][WARN] "
                f"device_id file missing: "
                f"{self.device_id_path}"
            )
            return "UNKNOWN"

        except Exception as e:
            log(
                f"[RECORD][WARN] "
                f"device_id read failed: {e}"
            )
            return "UNKNOWN"

        if not DEVICE_ID_PATTERN.fullmatch(device_id):
            log(
                f"[RECORD][WARN] "
                f"invalid device_id: {device_id!r}"
            )
            return "UNKNOWN"

        log(f"[RECORD] device_id: {device_id}")
        return device_id

    @staticmethod
    def _fmt_dt(value) -> str:
        if value is None:
            return ""

        if isinstance(value, datetime.datetime):
            return value.astimezone(JST).strftime(
                "%Y-%m-%d %H:%M:%S"
            )

        return str(value)

    def _atomic_write_text(
        self,
        path: str,
        text_data: str
    ):
        tmp_path = path + ".tmp"

        with open(
            tmp_path,
            "w",
            encoding="utf-8",
            newline=""
        ) as f:
            f.write(text_data)
            f.flush()
            os.fsync(f.fileno())

        os.replace(tmp_path, path)

    def _read_records_unlocked(self):
        if not os.path.exists(self.csv_path):
            return []

        rows = []

        with open(
            self.csv_path,
            "r",
            encoding="utf-8",
            newline=""
        ) as f:
            reader = csv.DictReader(f)

            for row in reader:
                normalized = {
                    field: row.get(field, "")
                    for field in self.FIELDS
                }

                rows.append(normalized)

        return rows

    def _write_records_unlocked(self, rows):
        tmp_path = self.csv_path + ".tmp"

        with open(
            tmp_path,
            "w",
            encoding="utf-8",
            newline=""
        ) as f:
            writer = csv.DictWriter(
                f,
                fieldnames=self.FIELDS
            )

            writer.writeheader()
            writer.writerows(rows)

            f.flush()
            os.fsync(f.fileno())

        os.replace(
            tmp_path,
            self.csv_path
        )

    def _write_readme_unlocked(self, rows):
        rows_sorted = sorted(
            rows,
            key=lambda r: r.get(
                "start_time",
                ""
            ),
            reverse=True,
        )

        lines = [
            "STREET \u8a18\u9332\u7ba1\u7406\u60c5\u5831",
            "",
            "\u203b photos/ \u5185\u306e\u5143\u30c7\u30fc\u30bf\u306f\u5909\u66f4\u3057\u3066\u3044\u307e\u305b\u3093\u3002",
            (
                "\u203b status: "
                "OK=\u6b63\u5e38\u7d42\u4e86 / "
                "ERROR=\u7d42\u4e86\u51e6\u7406\u30a8\u30e9\u30fc / "
                "INTERRUPTED=\u8a18\u9332\u672a\u5b8c\u4e86\u306e\u53ef\u80fd\u6027"
            ),
            (
                "\u203b gps_status: "
                "OK=\u4f4d\u7f6e\u60c5\u5831\u3042\u308a / "
                "PARTIAL=\u4e00\u90e8\u306e\u307f / "
                "NO_FIX=\u4f4d\u7f6e\u60c5\u5831\u306a\u3057 / "
                "UNKNOWN=\u5224\u5b9a\u4e0d\u80fd"
            ),
            "",
        ]

        if not rows_sorted:
            lines.append(
                "\u8a18\u9332\u306f\u307e\u3060\u3042\u308a\u307e\u305b\u3093\u3002"
            )

        else:
            for row in rows_sorted:
                lines.extend([
                    "----------------------------------------",

                    (
                        "\u8a18\u9332\u30d5\u30a9\u30eb\u30c0: "
                        f"{row.get('folder', '')}"
                    ),

                    (
                        "\u7aef\u672bID: "
                        f"{row.get('device_id', '')}"
                    ),

                    (
                        "\u8a18\u9332\u958b\u59cb: "
                        + (
                            row.get("start_time", "")
                            or "\u4e0d\u660e"
                        )
                    ),

                    (
                        "\u8a18\u9332\u7d42\u4e86: "
                        + (
                            row.get("end_time", "")
                            or "\u4e0d\u660e"
                        )
                    ),

                    (
                        "\u64ae\u5f71\u679a\u6570: "
                        f"{row.get('photo_count', '0')}\u679a"
                    ),

                    (
                        "GPS\u72b6\u614b: "
                        f"{row.get('gps_status', '')}"
                    ),

                    (
                        "\u7d42\u4e86\u72b6\u614b: "
                        f"{row.get('status', '')}"
                    ),

                    (
                        "\u5099\u8003: "
                        f"{row.get('memo', '')}"
                    ),
                ])

            lines.append(
                "----------------------------------------"
            )

        self._atomic_write_text(
            self.readme_path,
            "\n".join(lines) + "\n"
        )
    @staticmethod
    def _count_photos(
        session_dir: str
    ) -> int:
        try:
            return sum(
                1
                for name in os.listdir(
                    session_dir
                )
                if re.fullmatch(
                    r"KGM\d{14}\.jpg",
                    name,
                    re.IGNORECASE
                )
                and os.path.isfile(
                    os.path.join(
                        session_dir,
                        name
                    )
                )
            )

        except Exception:
            return 0

    @staticmethod
    def _gps_status(
        csv_path: str | None,
        photo_count: int
    ) -> str:

        if (
            not csv_path
            or not os.path.exists(csv_path)
        ):
            return "UNKNOWN"

        valid_track_rows = 0
        photo_rows = 0
        photo_rows_with_fix = 0

        try:
            with open(
                csv_path,
                "r",
                encoding="utf-8"
            ) as f:

                for line in f:
                    line = line.strip()

                    if not line:
                        continue

                    parts = line.split(",")

                    if len(parts) < 3:
                        continue

                    lat_s = parts[1].strip()
                    lon_s = parts[2].strip()

                    has_fix = False

                    if lat_s and lon_s:
                        try:
                            float(lat_s)
                            float(lon_s)
                            has_fix = True

                        except ValueError:
                            has_fix = False

                    if has_fix:
                        valid_track_rows += 1

                    if (
                        len(parts) >= 4
                        and parts[3].strip()
                    ):
                        photo_rows += 1

                        if has_fix:
                            photo_rows_with_fix += 1

        except Exception:
            return "UNKNOWN"

        if photo_count > 0:

            if photo_rows_with_fix <= 0:
                return "NO_FIX"

            if (
                photo_rows_with_fix
                == photo_rows
                and photo_rows
                == photo_count
            ):
                return "OK"

            return "PARTIAL"

        if valid_track_rows > 0:
            return "OK"

        return "NO_FIX"

    def begin_session(
        self,
        session_name: str,
        session_dir: str,
        csv_path: str,
        start_dt_jst: datetime.datetime,
    ):
        data = {
            "folder": session_name,
            "device_id": self.device_id,
            "start_time": self._fmt_dt(
                start_dt_jst
            ),
            "session_dir": session_dir,
            "csv_path": csv_path,
        }

        self._atomic_write_text(
            self.active_path,
            json.dumps(
                data,
                ensure_ascii=False,
                indent=2
            ) + "\n",
        )

        log(
            "[RECORD] active session saved: "
            f"{session_name}"
        )

    def clear_active(
        self,
        session_name: str
    ):
        if not os.path.exists(
            self.active_path
        ):
            return

        try:
            with open(
                self.active_path,
                "r",
                encoding="utf-8"
            ) as f:
                data = json.load(f)

            if (
                data.get("folder")
                != session_name
            ):
                return

        except Exception:
            pass

        try:
            os.remove(
                self.active_path
            )

            log(
                "[RECORD] active session cleared: "
                f"{session_name}"
            )

        except FileNotFoundError:
            pass

    def record_session(
        self,
        session_name: str,
        session_dir: str,
        csv_path: str | None,
        start_dt_jst,
        end_dt_jst,
        status: str,
    ):

        photo_count = self._count_photos(
            session_dir
        )

        gps_status = self._gps_status(
            csv_path,
            photo_count
        )

        new_row = {
            "folder": session_name,
            "device_id": self.device_id,

            "start_time": self._fmt_dt(
                start_dt_jst
            ),

            "end_time": self._fmt_dt(
                end_dt_jst
            ),

            "photo_count": str(
                photo_count
            ),

            "gps_status": gps_status,
            "status": status,
            "memo": "",
        }

        with self._lock:
            rows = (
                self._read_records_unlocked()
            )

            existing_index = None

            for i, row in enumerate(rows):

                if (
                    row.get("folder")
                    == session_name
                ):
                    existing_index = i
                    break

            if existing_index is None:
                rows.append(new_row)

            else:
                old_memo = (
                    rows[existing_index]
                    .get("memo", "")
                )

                if old_memo:
                    new_row["memo"] = old_memo

                rows[
                    existing_index
                ] = new_row

            self._write_records_unlocked(
                rows
            )

            self._write_readme_unlocked(
                rows
            )

        log(
            "[RECORD] updated: "
            f"{session_name} "
            f"status={status} "
            f"photos={photo_count} "
            f"gps={gps_status}"
        )

    def _recover_interrupted_session(
        self
    ):
        if not os.path.exists(
            self.active_path
        ):
            return

        try:
            with open(
                self.active_path,
                "r",
                encoding="utf-8"
            ) as f:
                data = json.load(f)

            session_name = str(
                data.get(
                    "folder",
                    ""
                )
            ).strip()

            session_dir = str(
                data.get(
                    "session_dir",
                    ""
                )
            ).strip()

            csv_path = str(
                data.get(
                    "csv_path",
                    ""
                )
            ).strip() or None

            start_time = str(
                data.get(
                    "start_time",
                    ""
                )
            ).strip()

            if (
                not session_name
                or not session_dir
            ):
                raise ValueError(
                    "active_session.json "
                    "is incomplete"
                )

            with self._lock:
                rows = (
                    self._read_records_unlocked()
                )

            for row in rows:
                if (
                    row.get("folder")
                    == session_name
                    and
                    row.get("status")
                    == "OK"
                ):
                    self.clear_active(
                        session_name
                    )
                    return

            self.record_session(
                session_name=session_name,
                session_dir=session_dir,
                csv_path=csv_path,
                start_dt_jst=start_time,
                end_dt_jst=None,
                status="INTERRUPTED",
            )

            log(
                "[RECORD][WARN] "
                "recovered interrupted session: "
                f"{session_name}"
            )

            self.clear_active(
                session_name
            )
        except Exception as e:
            log(
                "[RECORD][WARN] "
                "interrupted-session recovery "
                f"failed: {e}"
            )


# =====================
# GPS 
# =====================
class GPSLogger:
    def __init__(
        self,
        cache: GPSCache,
        session: SessionManager,
        led: LED | None = None,
        record_info: RecordInfoManager | None = None
    ):
        self.cache = cache
        self.session = session
        self.led = led
        self.record_info = record_info

        self._lock = threading.Lock()
        self._stop_evt = threading.Event()

        self._tick_thread: threading.Thread | None = None
        self._writer_thread: threading.Thread | None = None

        self.session_name: str | None = None
        self.session_dir: str | None = None
        self.csv_path: str | None = None
        self.gpx_path: str | None = None
        self.start_dt_jst: datetime.datetime | None = None

        self._q: Queue[str | None] = Queue()

        self._last_ts17_lock = threading.Lock()
        self._last_ts17: str | None = None

    def is_running(self) -> bool:
        with self._lock:
            th = self._tick_thread
        return th is not None and th.is_alive()

    def _set_last_ts17(self, ts17: str):
        with self._last_ts17_lock:
            self._last_ts17 = ts17

    def get_last_ts17(self):
        with self._last_ts17_lock:
            return self._last_ts17

    def _now_ts17(self) -> str:
        dt = datetime.datetime.now(JST)
        return dt.strftime("%Y%m%d%H%M%S") + f"{dt.microsecond//1000:03d}"

    def _enqueue_gps_row(self, ts17: str):
        fix = self.cache.get_recent_fix()
        if fix:
            lat = float(fix["lat"])
            lon = float(fix["lon"])
            line = f"{ts17},{lat:.8f},{lon:.8f}\n"
        else:
            line = f"{ts17},,\n"
        self._q.put(line)

    def append_photo_row(self, rel_path: str, fix_for_row: dict | None):
        if not self.is_running() or not self.csv_path:
            return

        ts17 = self.get_last_ts17() or self._now_ts17()

        if fix_for_row:
            lat = float(fix_for_row["lat"])
            lon = float(fix_for_row["lon"])
            line = f"{ts17},{lat:.8f},{lon:.8f},{rel_path}\n"
        else:
            line = f"{ts17},,,{rel_path}\n"

        self._q.put(line)
        log(f"[CSV] queued photo row: {line.strip()}")

    def start(self):
        if self.is_running():
            log("[LOGGER] already running")
            return

        ts14 = datetime.datetime.now(JST).strftime("%Y%m%d%H%M%S")
        session_name = f"KGM{ts14}"

        session_dir = self.session.start(session_name)
        csv_path = os.path.join(session_dir, f"{session_name}.csv")
        gpx_path = os.path.join(session_dir, f"{session_name}.gpx")

        with open(csv_path, "a", encoding="utf-8") as f:
            f.write("")
            f.flush()

        with self._lock:
            self.session_name = session_name
            self.session_dir = session_dir
            self.csv_path = csv_path
            self.gpx_path = gpx_path
            self.start_dt_jst = datetime.datetime.now(JST)

            self._stop_evt.clear()
            with self._last_ts17_lock:
                self._last_ts17 = None

            while True:
                try:
                    self._q.get_nowait()
                except Empty:
                    break

            if self.led:
                self.led.on()

            self._writer_thread = threading.Thread(target=self._writer_loop, daemon=True)
            self._tick_thread = threading.Thread(target=self._tick_loop, daemon=True)
            self._writer_thread.start()
            self._tick_thread.start()

            log(f"[LOGGER] START: {self.session_name}")
            log(f"[SESSION] dir: {session_dir}")
            
            if self.record_info:
                try:
                    self.record_info.begin_session(
                        session_name=self.session_name,
                        session_dir=self.session_dir,
                        csv_path=self.csv_path,
                        start_dt_jst=self.start_dt_jst,
                    )

                except Exception as e:
                    log(
                        "[RECORD][WARN] "
                        f"begin_session failed: {e}"
                    )

    def has_pending_stop(self) -> bool:
        with self._lock:
            return (
                self.session_name is not None
                and self.session_dir is not None
                and self.csv_path is not None
            )

    def stop(self) -> bool:
        with self._lock:
            th_tick = self._tick_thread
            th_writer = self._writer_thread
            running = th_tick is not None and th_tick.is_alive()

            if running:
                self._stop_evt.set()
            elif self.session_name is None:
                log("[LOGGER] not running")
                return True

        if running:
            th_tick.join(timeout=3)
            self._q.put(None)
            if th_writer:
                th_writer.join(timeout=6)

        end_dt_jst = datetime.datetime.now(JST)
        errors = []

        try:
            assert self.csv_path and self.gpx_path and self.session_name
            generate_gpx_from_csv(self.csv_path, self.gpx_path, self.session_name)
            log(f"[GPX] generated: {self.gpx_path}")
        except Exception as e:
            log(f"[GPX][ERROR] {e}")
            errors.append("GPX")

        try:
            assert self.session_dir and self.session_name and self.start_dt_jst
            yymmdd = self.session_name[5:11]
            track_name = f"{yymmdd}_001"
            write_kgm_index(self.session_dir, self.start_dt_jst, end_dt_jst, track_name)
            log(f"[INDEX] generated: {os.path.join(self.session_dir, 'KGMindex.txt')}")
        except Exception as e:
            log(f"[INDEX][ERROR] {e}")
            errors.append("INDEX")

        try:
            assert self.session_dir and self.session_name and self.gpx_path
            create_gpkg_from_gpx(self.session_dir, self.session_name, self.gpx_path)
        except Exception as e:
            log(f"[GPKG][ERROR] {e}")
            errors.append("GPKG")

        try:
            assert self.session_dir and self.session_name and self.csv_path
            create_photopoints_from_csv(self.session_dir, self.session_name, self.csv_path)
        except Exception as e:
            log(f"[PHOTOPTS][ERROR] {e}")
            errors.append("PHOTOPTS")

        with self._lock:
            self._tick_thread = None
            self._writer_thread = None

        if errors:

            if self.record_info:
                try:
                    assert (
                        self.session_name
                        and self.session_dir
                    )

                    self.record_info.record_session(
                        session_name=self.session_name,
                        session_dir=self.session_dir,
                        csv_path=self.csv_path,
                        start_dt_jst=self.start_dt_jst,
                        end_dt_jst=end_dt_jst,
                        status="ERROR",
                    )

                except Exception as e:
                    log(
                        "[RECORD][WARN] "
                        f"ERROR record failed: {e}"
                    )

            log(
                "[LOGGER][ERROR] STOP failed: "
                + ",".join(errors)
            )

            log(
                "[LOGGER] "
                "Long press again to retry STOP"
            )

            return False
        if self.record_info:

            try:
                assert (
                    self.session_name
                    and self.session_dir
                )

                self.record_info.record_session(
                    session_name=self.session_name,
                    session_dir=self.session_dir,
                    csv_path=self.csv_path,
                    start_dt_jst=self.start_dt_jst,
                    end_dt_jst=end_dt_jst,
                    status="OK",
                )

                if self.session_name:
                    self.record_info.clear_active(
                        self.session_name
                    )

            except Exception as e:
                log(
                    "[RECORD][WARN] "
                    f"OK record failed: {e}"
                )
        log(f"[LOGGER] STOP: {self.session_name}")
        self.session.end()

        with self._lock:
            self.session_name = None
            self.session_dir = None
            self.csv_path = None
            self.gpx_path = None
            self.start_dt_jst = None

        return True

    def _writer_loop(self):
        assert self.csv_path is not None
        try:
            with open(self.csv_path, "a", encoding="utf-8") as f:
                while True:
                    item = self._q.get()
                    if item is None:
                        break
                    f.write(item)
                    f.flush()
        except Exception as e:
            log(f"[WRITER][ERROR] {e}")

    def _tick_loop(self):
        next_tick = time.monotonic()
        while not self._stop_evt.is_set():
            next_tick += 1.0
            ts17 = self._now_ts17()
            self._set_last_ts17(ts17)
            self._enqueue_gps_row(ts17)

            sleep_time = next_tick - time.monotonic()
            if sleep_time > 0:
                time.sleep(sleep_time)


# =====================
# main
# =====================
capture_lock = threading.Lock()


def main():
    os.makedirs(OUTPUT_DIR, exist_ok=True)
    cam_cmd = pick_camera_command()

    cache = GPSCache()
    gps_stop = threading.Event()
    threading.Thread(
        target=gps_reader_thread,
        args=(cache, gps_stop),
        daemon=True
    ).start()

    green_led = LED(GREEN_LED_GPIO)
    red_led = LED(RED_LED_GPIO)

    led_lock = threading.Lock()

    def all_off():
        with led_lock:
            green_led.off()
            red_led.off()

    def green_hold():
        with led_lock:
            green_led.off()
            red_led.off()
            green_led.on()

    def green_running():
        with led_lock:
            green_led.off()
            red_led.off()
            green_led.blink(on_time=0.7, off_time=0.7, background=True)

    def gps_warning():
        with led_lock:
            green_led.off()
            red_led.off()
            red_led.blink(
                on_time=GPS_WARNING_BLINK_SEC,
                off_time=GPS_WARNING_BLINK_SEC,
                background=True
            )

    def photo_success():
        all_off()
        for _ in range(2):
            green_led.on()
            time.sleep(0.15)
            green_led.off()
            time.sleep(0.15)

    def photo_error():
        all_off()
        for _ in range(3):
            red_led.on()
            time.sleep(0.2)
            red_led.off()
            time.sleep(0.2)

    def fatal_error():
        all_off()
        red_led.blink(on_time=0.5, off_time=0.5, background=True)

    all_off()

    session = SessionManager(
        OUTPUT_DIR
    )

    record_info = None

    try:
        record_info = RecordInfoManager(
            info_dir=RECORD_INFO_DIR,
            device_id_path=DEVICE_ID_PATH,
        )

    except Exception as e:
        log(
            "[RECORD][WARN] "
            f"management disabled: {e}"
        )

    logger = GPSLogger(
        cache,
        session,
        led=None,
        record_info=record_info
    )

    button = Button(
        BUTTON_GPIO,
        pull_up=True,
        bounce_time=BOUNCE_SEC,
        hold_time=HOLD_TIME_SEC,
        hold_repeat=False,
    )

    state = {
        "long_pressed": False,
        "busy": False,
        "gps_warning": False,
        "gps_ever_fixed": False,
        "start_time": None,
        "last_fix_time": None,
        "fatal_error": False,
        "last_reconnect_attempt": 0.0,
    }

    def current_fix_ok():
        return cache.has_recent_valid_fix()

    def try_gpsd_reconnect():
        if not os.path.exists(GPS_DEVICE):
            log(f"[GPS][WARN] device missing: {GPS_DEVICE}")
            return False

        gpsdctl = shutil.which("gpsdctl")
        if not gpsdctl:
            log("[GPS][ERROR] gpsdctl not found")
            return False

        try:
            result = subprocess.run(
                ["sudo", "-n", gpsdctl, "add", GPS_DEVICE],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.PIPE,
                text=True,
                timeout=GPS_RECONNECT_TIMEOUT_SEC,
            )

            if result.returncode == 0:
                log(f"[GPS] reconnect requested: {GPS_DEVICE}")
                return True

            err = (result.stderr or "").strip()
            if err:
                log(f"[GPS][WARN] reconnect failed: {err}")
            else:
                log("[GPS][WARN] reconnect failed")
            return False

        except subprocess.TimeoutExpired:
            log("[GPS][WARN] reconnect timeout")
            return False

        except Exception as e:
            log(f"[GPS][WARN] reconnect error: {e}")
            return False

    def gps_monitor_loop():
        while True:
            time.sleep(0.5)

            if not logger.is_running():
                continue

            now = time.monotonic()
            fix_ok = current_fix_ok()

            if fix_ok:
                state["gps_ever_fixed"] = True
                state["last_fix_time"] = now

                if state["gps_warning"] and not state["busy"] and not state["fatal_error"]:
                    state["gps_warning"] = False
                    log("[GPS] fix restored")
                    green_running()

                continue

            if state["busy"] or state["fatal_error"]:
                continue

            warning_due = False

            if not state["gps_ever_fixed"]:
                if state["start_time"] is not None and (
                    now - state["start_time"]
                ) >= GPS_INITIAL_GRACE_SEC:
                    warning_due = True
            else:
                if state["last_fix_time"] is not None and (
                    now - state["last_fix_time"]
                ) >= GPS_LOST_GRACE_SEC:
                    warning_due = True

            if warning_due:
                if not state["gps_warning"]:
                    state["gps_warning"] = True
                    log("[GPS][WARN] GPS unavailable")
                    gps_warning()

                if (
                    now - state["last_reconnect_attempt"]
                ) >= GPS_RECONNECT_COOLDOWN_SEC:
                    state["last_reconnect_attempt"] = now
                    try_gpsd_reconnect()

                continue


    threading.Thread(target=gps_monitor_loop, daemon=True).start()

    def on_pressed():
        state["long_pressed"] = False

        if (
            logger.is_running()
            and not state["gps_warning"]
            and not state["fatal_error"]
            and current_fix_ok()
        ):
            all_off()

    def on_held():
        if state["busy"]:
            return
        state["long_pressed"] = True
        log("[BTN] long press detected")
        green_hold()

    def on_released():
        if state["long_pressed"]:
            state["long_pressed"] = False

            if state["busy"]:
                return

            state["busy"] = True
            try:
                all_off()

                if logger.has_pending_stop() and not logger.is_running():
                    log("[BTN] retry STOP")
                    ok = logger.stop()
                    if ok:
                        state["fatal_error"] = False
                        state["gps_warning"] = False
                        log("[BTN] STOP retry OK")
                        all_off()
                    else:
                        state["fatal_error"] = True
                        log("[BTN] STOP retry ERROR")
                        fatal_error()
                    return

                if logger.is_running():
                    log("[BTN] STOP")
                    ok = logger.stop()

                    state["gps_warning"] = False
                    state["gps_ever_fixed"] = False
                    state["start_time"] = None
                    state["last_fix_time"] = None
                    state["last_reconnect_attempt"] = 0.0

                    if ok:
                        state["fatal_error"] = False
                        log("[BTN] STOP OK")
                        all_off()
                    else:
                        state["fatal_error"] = True
                        log("[BTN] STOP ERROR")
                        fatal_error()
                    return

                log("[BTN] START")
                try:
                    logger.start()
                except Exception as e:
                    state["fatal_error"] = True
                    log(f"[LOGGER][ERROR] START failed: {e}")
                    fatal_error()
                    return

                if logger.is_running():
                    state["fatal_error"] = False
                    state["gps_warning"] = False
                    state["gps_ever_fixed"] = False
                    state["start_time"] = time.monotonic()
                    state["last_fix_time"] = None
                    state["last_reconnect_attempt"] = 0.0
                    log("[BTN] START OK")
                    green_running()
                else:
                    state["fatal_error"] = True
                    log("[BTN] START ERROR")
                    fatal_error()

            finally:
                state["busy"] = False
            return

        if not logger.is_running():
            log("[BTN] short press ignored")
            return

        if state["fatal_error"]:
            log("[BTN] short press ignored: fatal error")
            return

        if state["gps_warning"] or not current_fix_ok():
            log("[BTN] short press ignored: GPS unavailable")

            # Show immediate photo failure
            photo_error()

            # Enter GPS warning mode
            state["gps_warning"] = True

            # Keep red slow blinking until GPS recovers
            gps_warning()

            return

        if state["busy"]:
            return

        if not capture_lock.acquire(False):
            return

        state["busy"] = True

        try:
            all_off()
            log("[BTN] PHOTO")

            now_jst = datetime.datetime.now(JST)
            save_dir = session.current_dir()
            ts14 = now_jst.strftime("%Y%m%d%H%M%S")
            photo_name = f"KGM{ts14}.jpg"
            out_jpg = os.path.join(save_dir, photo_name)

            subprocess.run(
                [
                    cam_cmd,
                    "--output", out_jpg,
                    "--timeout", str(CAPTURE_TIMEOUT_MS),
                    "--shutter", str(SHUTTER_US),
                    "--gain", str(GAIN),
                ],
                check=True,
                timeout=CAMERA_WATCHDOG_SEC,
            )

            if not os.path.exists(out_jpg) or os.path.getsize(out_jpg) == 0:
                raise RuntimeError("Camera did not create a valid photo file")

            fix = get_fix_for_capture(cache)

            if fix:
                try:
                    exiftool_geotag(out_jpg, fix)
                except Exception as e:
                    log(f"[EXIF][WARN] geotag failed: {e}")

            sess_name = session.current_session_name()
            if sess_name:
                rel_path = f"/{sess_name}/{photo_name}"
                logger.append_photo_row(rel_path, fix)

            log(f"[PHOTO] saved: {out_jpg}")
            photo_success()

            if logger.is_running():
                if state["gps_warning"]:
                    gps_warning()
                else:
                    green_running()

        except subprocess.TimeoutExpired:
            log(f"[CAMERA][ERROR] timeout after {CAMERA_WATCHDOG_SEC} sec")
            try:
                if "out_jpg" in locals() and os.path.exists(out_jpg):
                    os.remove(out_jpg)
                    log("[PHOTO] incomplete file removed")
            except Exception as cleanup_error:
                log(f"[PHOTO][WARN] cleanup failed: {cleanup_error}")

            photo_error()
            if logger.is_running():
                if state["gps_warning"]:
                    gps_warning()
                else:
                    green_running()

        except subprocess.CalledProcessError as e:
            log(f"[CAMERA][ERROR] command failed: {e}")
            try:
                if "out_jpg" in locals() and os.path.exists(out_jpg):
                    os.remove(out_jpg)
                    log("[PHOTO] incomplete file removed")
            except Exception as cleanup_error:
                log(f"[PHOTO][WARN] cleanup failed: {cleanup_error}")

            photo_error()
            if logger.is_running():
                if state["gps_warning"]:
                    gps_warning()
                else:
                    green_running()

        except Exception as e:
            log(f"[PHOTO][ERROR] capture failed: {e}")
            try:
                if "out_jpg" in locals() and os.path.exists(out_jpg):
                    os.remove(out_jpg)
                    log("[PHOTO] incomplete file removed")
            except Exception as cleanup_error:
                log(f"[PHOTO][WARN] cleanup failed: {cleanup_error}")

            photo_error()
            if logger.is_running():
                if state["gps_warning"]:
                    gps_warning()
                else:
                    green_running()

        finally:
            state["busy"] = False
            capture_lock.release()

    button.when_pressed = on_pressed
    button.when_held = on_held
    button.when_released = on_released

    log("STREET ready")
    log("Long press: START / STOP")
    log("Short press after START: PHOTO")
    log(
        f"GPS warning: {GPS_INITIAL_GRACE_SEC}s initial / "
        f"{GPS_LOST_GRACE_SEC}s after fix"
    )

    try:
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        log("Exit")
    finally:
        gps_stop.set()
        all_off()


if __name__ == "__main__":
    main()
