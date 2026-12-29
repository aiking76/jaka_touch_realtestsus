"""Append a short entry to the existing offline worklog. Python 3.9+, no dependencies."""
import argparse
import base64
import hashlib
import json
import os
import sys
from datetime import date, datetime
from pathlib import Path
from urllib.parse import quote

LOG = Path(__file__).resolve().parents[1] / "output/Zu7Tool/工作日志.html"
BEGIN = b'<script id="worklog-data" type="application/json">'
END = b'</script>'


def existing_file(name):
    if name.startswith(("\\\\", "//")):
        raise ValueError("请用本机已有文件")
    file = Path(name).resolve(strict=True)
    if not file.is_file():
        raise ValueError(f"未找到文件 {file}")
    return file


def link(file, folder):
    try:
        return quote(Path(os.path.relpath(file, folder)).as_posix(), safe="/")
    except ValueError:
        return file.as_uri()


def update(log, args):
    now = datetime.now()
    day = (args.date or now.date()).isoformat()
    page = log.read_bytes()
    prefix, found, rest = page.rpartition(BEGIN)
    data, close, suffix = rest.partition(END)
    if not found or not close:
        raise ValueError("未找到日志数据区，已停止写入")
    journal = json.loads(data)
    entries = journal["entries"]
    if args.list:
        for item in entries:
            if item["day"] == day:
                print(item["time"], item["text"])
        return
    if not args.text or not args.text.strip():
        raise ValueError("请写一句本次进展")
    entry = {"day": day, "text": args.text.strip()}
    for key in ("fix", "next"):
        value = getattr(args, key)
        if value and value.strip():
            entry[key] = value.strip()
    if args.file:
        entry["files"] = [{"name": f.name, "url": link(f, log.parent)}
                          for f in dict.fromkeys(map(existing_file, args.file))]
    images = []
    for name in args.image:
        f = existing_file(name)
        if f.suffix.lower() not in (".png", ".jpg", ".jpeg", ".webp"):
            raise ValueError("仅可复用已有的 PNG、JPEG 或 WebP 图片")
        raw = f.read_bytes()
        key = hashlib.sha256(raw).hexdigest()
        if key not in journal["images"]:
            mime = f.suffix.lower()[1:].replace("jpg", "jpeg")
            journal["images"][key] = f"data:image/{mime};base64," + base64.b64encode(raw).decode("ascii")
        if key not in images:
            images.append(key)
    if images:
        entry["images"] = images
    if any({k: v for k, v in row.items() if k != "time"} == entry for row in entries):
        print(f"{day} 已有相同记录，跳过")
        return
    entry["time"] = now.strftime("%H:%M") if day == now.date().isoformat() else ""
    entries.append(entry)
    # Only replace the data block. Leave the existing HTML, styles and model bytes intact.
    body = json.dumps(journal, ensure_ascii=False, separators=(",", ":")).replace("<", "\\u003c")
    tmp = log.with_suffix(".html.writing")
    out = tmp.open("xb")
    try:
        with out:
            out.writelines((prefix, BEGIN, body.encode("utf-8"), END, suffix))
            out.flush()
            os.fsync(out.fileno())
        if log.read_bytes() != page:
            raise ValueError("日志已被其他人更新，请重试")
        os.replace(tmp, log)
    except BaseException:
        tmp.unlink(missing_ok=True)
        raise
    print(f"{day} 已追加 · {entry['text']}")


if __name__ == "__main__":
    if os.name == "nt":
        sys.stdout.reconfigure(encoding="utf-8")
        sys.stderr.reconfigure(encoding="utf-8")
    p = argparse.ArgumentParser(description="向现有工作日志追加一条记录，默认按电脑本地日期归档。")
    p.add_argument("text", nargs="?", help="本次完成的工作或验证结果")
    p.add_argument("--fix", help="解决的问题")
    p.add_argument("--next", help="待确认或下一步")
    p.add_argument("--file", action="append", default=[], help="已有成果的本地路径，仅链接，可重复")
    p.add_argument("--image", action="append", default=[], help="仅限本次交互已有的必要配图，原样复制，可重复")
    p.add_argument("--date", type=date.fromisoformat, help="补记日期 YYYY-MM-DD")
    p.add_argument("--list", action="store_true", help="显示当天追加的简短记录")
    try:
        update(LOG, p.parse_args())
    except (OSError, ValueError) as error:
        p.exit(1, f"未更新工作日志。{error}\n")
