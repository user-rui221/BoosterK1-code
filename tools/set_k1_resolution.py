#!/usr/bin/env python3
"""Set the default Booster Studio K1 RGB-D camera to 640×480 on Linux."""

import argparse
from contextlib import contextmanager
import hashlib
import io
import json
import os
from pathlib import Path
import re
import shutil
import stat
import sys
import tempfile
import xml.etree.ElementTree as ET
import zipfile


SEED_PATH = Path("resources/app/booster-native/statics/virtual-robot/library-seed")
ASSET = Path("assets/robot_k1.basset")
CATALOG = Path("seed-manifest.json")
TARGET_RESOLUTION = "640 480"


def find_seed(studio_root):
    if studio_root is None:
        executable = shutil.which("booster-studio")
        if executable is None:
            raise ValueError("找不到 booster-studio，请用 --studio-root 指定安装目录。")
        binary = Path(executable).resolve()
        studio_root = binary.parent.parent if binary.parent.name == "bin" else binary.parent
    seed = studio_root.resolve() / SEED_PATH
    for path in (ASSET, CATALOG):
        if not stat.S_ISREG((seed / path).lstat().st_mode):
            raise ValueError(f"安装目录中的文件不是普通文件：{path}")
    return seed


def sha256(content):
    return hashlib.sha256(content).hexdigest()


def catalog_entry(catalog, asset):
    entries = [item for item in catalog["assets"] if item.get("preferred_key") == "robot_k1"]
    if len(entries) != 1:
        raise ValueError("种子清单中没有唯一的 robot_k1 条目。")
    entry = entries[0]
    if entry["sha256"] != sha256(asset) or entry["size"] != len(asset):
        raise ValueError("K1 资产与种子清单的 SHA-256 或字节数不匹配。")
    return entry


def open_zip(content):
    return zipfile.ZipFile(io.BytesIO(content))


def replace_zip_member(archive, member, content):
    result = io.BytesIO()
    with zipfile.ZipFile(result, "w") as output:
        for entry in archive.infolist():
            original = archive.read(entry)
            output.writestr(entry, content if entry.filename == member else original)
    return result.getvalue()


def transform_seed(original):
    asset, catalog_bytes = original
    catalog = json.loads(catalog_bytes)
    entry = catalog_entry(catalog, asset)
    with open_zip(asset) as package:
        manifest = json.loads(package.read("manifest.json"))
        if (
            manifest["id"] != "robot_k1"
            or manifest["origin"] != "builtin"
            or manifest["robot_model"] != "K1"
            or not all(entry.get(key) and entry[key] == manifest.get(key)
                       for key in ("builtin_id", "builtin_revision"))
        ):
            raise ValueError("K1 默认资产的身份或版本与种子清单不匹配。")
        model_name = manifest["mjspec_zip"]
        with open_zip(package.read(model_name)) as model:
            xml = model.read("K1.xml")
            cameras = ET.fromstring(xml).findall(".//camera[@name='rgbd_camera']")
            if len(cameras) != 1:
                raise ValueError("K1.xml 中没有唯一的 rgbd_camera。")
            resolution = cameras[0].get("resolution", "")
            if not re.fullmatch(r"[1-9][0-9]*\s+[1-9][0-9]*", resolution):
                raise ValueError("rgbd_camera 的 resolution 格式不受支持。")
            if resolution.split() == TARGET_RESOLUTION.split():
                return resolution, original
            updated, count = re.subn(
                rb"""(<camera\b[^>]*\bname=(?:"rgbd_camera"|'rgbd_camera')[^>]*\bresolution=)(["'])([^"']*)(\2)""",
                lambda match: match[1] + match[2] + TARGET_RESOLUTION.encode() + match[4],
                xml,
            )
            new_camera = ET.fromstring(updated).find(".//camera[@name='rgbd_camera']")
            if count != 1 or new_camera.get("resolution") != TARGET_RESOLUTION:
                raise ValueError("无法安全替换 K1.xml 中的相机尺寸。")
            new_model = replace_zip_member(model, "K1.xml", updated)
        new_asset = replace_zip_member(package, model_name, new_model)
    entry.update(sha256=sha256(new_asset), size=len(new_asset))
    new_catalog = (json.dumps(catalog, ensure_ascii=False, indent=2) + "\n").encode()
    return resolution, (new_asset, new_catalog)


@contextmanager
def temporary_file(parent):
    handle, name = tempfile.mkstemp(dir=parent)
    os.close(handle)
    path = Path(name)
    try:
        yield path
    finally:
        path.unlink(missing_ok=True)


def write_backup(path, original):
    with temporary_file(path.parent) as temporary:
        with zipfile.ZipFile(temporary, "w", compression=zipfile.ZIP_DEFLATED) as backup:
            backup.writestr(ASSET.as_posix(), original[0])
            backup.writestr(CATALOG.as_posix(), original[1])
        os.link(temporary, path)


def read_backup(path):
    with zipfile.ZipFile(path) as backup:
        return backup.read(ASSET.as_posix()), backup.read(CATALOG.as_posix())


def replace_file(path, content):
    permissions = path.stat()
    with temporary_file(path.parent) as temporary:
        with temporary.open("wb") as stream:
            stream.write(content)
            owner = os.fstat(stream.fileno())
            if (owner.st_uid, owner.st_gid) != (permissions.st_uid, permissions.st_gid):
                os.fchown(stream.fileno(), permissions.st_uid, permissions.st_gid)
            os.fchmod(stream.fileno(), stat.S_IMODE(permissions.st_mode))
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temporary, path)


def update_seed(paths, current, desired):
    replaced = []
    try:
        for path, previous, replacement in zip(paths, current, desired):
            if previous != replacement:
                replace_file(path, replacement)
                replaced.append((path, previous))
        if tuple(path.read_bytes() for path in paths) != desired:
            raise OSError("写入后校验失败。")
    except BaseException:
        for path, previous in reversed(replaced):
            replace_file(path, previous)
        raise


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=("status", "install", "restore"))
    parser.add_argument("--studio-root", type=Path, help="Booster Studio 安装目录")
    parser.add_argument("--backup", type=Path, default=Path("k1-original-seed.zip"),
                        help="备份文件，默认 k1-original-seed.zip")
    args = parser.parse_args()
    seed = find_seed(args.studio_root)
    paths = (seed / ASSET, seed / CATALOG)
    current = tuple(path.read_bytes() for path in paths)

    if args.action == "status":
        resolution, _ = transform_seed(current)
        print(f"安装种子的 K1 相机分辨率为 {'×'.join(resolution.split())}，清单校验通过。")
        return

    backup_exists = args.backup.exists()
    if args.action == "restore" and not backup_exists:
        raise ValueError("找不到原始种子备份，请用 --backup 指定安装时使用的文件。")
    original = read_backup(args.backup) if backup_exists else current
    resolution, patched = transform_seed(original)
    if any(value not in (old, new) for value, old, new in zip(current, original, patched)):
        raise ValueError("安装文件与此备份不匹配。若 Studio 已升级，请为新版本使用新的备份文件。")
    desired = original if args.action == "restore" else patched
    if current == desired:
        print("安装种子已是目标配置。")
        return
    if not all(os.access(path.parent, os.W_OK) for path in paths):
        raise PermissionError("安装目录不可写，请使用管理员权限运行。")
    if not backup_exists:
        write_backup(args.backup, original)
    update_seed(paths, current, desired)
    final_resolution = resolution if args.action == "restore" else TARGET_RESOLUTION
    print(f"K1 默认相机已设为 {'×'.join(final_resolution.split())}。请重新启动 Studio。")


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError, KeyError, zipfile.BadZipFile, ET.ParseError) as error:
        sys.exit(f"操作失败：{error}")
