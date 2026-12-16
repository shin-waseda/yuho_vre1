#!/usr/bin/env python3
"""PC に挿した SD カードから yuho のログを logs/ に取り込み、.bin の隣に .csv も作る。

SD の中身 (Core/Src/interface/sdcard.c):
    <dir>/<prefix>_NNNN.bin        まだ UART で送っていないログ (古いプログラムのものは .csv)
    sent/<dir>/<prefix>_NNNN.bin   UART で送った (SD_DUMP) ログ
どちらも logs/<dir>/<file> に置く (sent/ は外す。get_log.py で受け取ったときと同じ場所)。

- 同じ名前で中身も同じファイルが logs/ にあれば取り込まない (何度実行してもよい)。
  「中身も同じ」は、大きさと先頭・末尾の 64KB で見る (2026-12-16。前は SD のファイルを毎回全部読んで比べていて、
  取り込み済みのログが溜まるほど遅かった)。全部読んで比べるなら --verify。
- 同じ名前で中身が違えば、上書きせず _dup1, _dup2 ... を付ける (get_log.save_file と同じ)。
- .bin は隣に同じ名前の .csv を作る (get_log.ylog_to_csv と同じ。ev_text 付き)。
- SD のファイルは消さない・動かさない (読むだけ)。

使い方:
    python tools/sd_import.py              # 挿してある SD カードを探して取り込む
    python tools/sd_import.py D:           # ドライブを決める
    python tools/sd_import.py --wait       # SD カードが挿されるまで待ってから取り込む
    python tools/sd_import.py --dry-run    # 何を取り込むかを表示するだけ
    python tools/sd_import.py --verify     # 取り込み済みかを、中身を全部読んで比べる (遅い)
"""

import argparse
import re
import string
import struct
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import get_log  # tools/get_log.py

ROOT = Path(__file__).resolve().parent.parent
SENT_DIR = "sent"
LOG_EXTS = (".bin", ".csv")
LOG_NAME = re.compile(r"^.+_\d{4}\.(bin|csv)$", re.I)  # sdcard.c の "%s/%s_%04lu.%s"
SKIP_DIRS = {"system volume information", "$recycle.bin"}
QUICK_BYTES = 64 * 1024  # 取り込み済みかを見るときに比べる、先頭と末尾の長さ


def removable_drives():
    """Windows の取り外しできるドライブ (SD カード・USB メモリ) の一覧 ("D:\\" など)。"""
    if sys.platform != "win32":
        return []
    import ctypes
    k32 = ctypes.windll.kernel32
    mask = k32.GetLogicalDrives()
    out = []
    for i, letter in enumerate(string.ascii_uppercase):
        if mask & (1 << i):
            root = f"{letter}:\\"
            if k32.GetDriveTypeW(root) == 2:  # DRIVE_REMOVABLE
                out.append(root)
    return out


def find_logs(sd: Path):
    """SD のログを [(SD 上のパス, logs/ の下に置くパス), ...] で返す (<dir>/ と sent/<dir>/ の1段下だけ見る)。"""
    found = []

    def scan(base: Path, prefix: str):
        try:
            dirs = sorted(p for p in base.iterdir() if p.is_dir())
        except OSError:
            return
        for d in dirs:
            if d.name.lower() in SKIP_DIRS or d.name.startswith(".") or (not prefix and d.name == SENT_DIR):
                continue
            try:
                files = sorted(f for f in d.iterdir() if f.is_file())
            except OSError:
                continue
            for f in files:
                if f.suffix.lower() in LOG_EXTS and LOG_NAME.match(f.name):
                    found.append((f, f"{d.name}/{f.name}"))

    scan(sd, "")
    scan(sd / SENT_DIR, SENT_DIR)
    return found


def find_sd(drive=None):
    """取り込む SD を決める。決まらなければ (None, 理由)。"""
    if drive:
        p = Path(drive if not re.fullmatch(r"[A-Za-z]:?", drive) else drive[0] + ":\\")
        if not p.exists():
            return None, f"{drive} が見つからない (SD カードは挿してある?)"
        return p, None
    cands = [Path(d) for d in removable_drives()]
    with_logs = []
    for d in cands:
        try:
            if find_logs(d):
                with_logs.append(d)
        except OSError:
            pass  # カードの入っていないカードリーダーなど
    if len(with_logs) == 1:
        return with_logs[0], None
    if len(with_logs) > 1:
        return None, "ログのあるドライブが複数ある: " + ", ".join(str(d) for d in with_logs) + " (ドライブを指定して)"
    if cands:
        return None, "取り外しできるドライブ (" + ", ".join(str(d) for d in cands) + ") にログが見つからない"
    return None, "SD カードが見つからない"


def dest_path(out_root: Path, rel: str) -> Path:
    """rel を置く logs/ の下のパス (get_log.save_file と同じ名前の直し方)。"""
    parts = [get_log.safe_name(p, "_") for p in rel.replace("\\", "/").split("/") if p not in ("", ".", "..")]
    return out_root.joinpath(*(parts or ["unnamed"]))


def head_tail(path: Path, size: int):
    """ファイルの先頭と末尾の QUICK_BYTES (短ければ全部)。"""
    with open(path, "rb") as f:
        if size <= 2 * QUICK_BYTES:
            return f.read(), b""
        head = f.read(QUICK_BYTES)
        f.seek(size - QUICK_BYTES)
        return head, f.read()


def already_imported(src: Path, dest: Path, verify=False) -> bool:
    """同じ名前 (と _dupN) で中身も同じものが logs/ にあるか (save_file が飛ばすか)。
    ふつうは大きさと先頭・末尾だけを比べる (SD を全部は読まない)。verify なら全部読んで比べる。"""
    size = src.stat().st_size
    cands = [dest] + sorted(dest.parent.glob(f"{dest.stem}_dup*{dest.suffix}"))
    cands = [c for c in cands if c.exists() and c.stat().st_size == size]
    if not cands:
        return False
    if verify:
        data = src.read_bytes()
        return any(c.read_bytes() == data for c in cands)
    key = head_tail(src, size)
    return any(head_tail(c, size) == key for c in cands)


def import_logs(sd: Path, out_root: Path, dry_run=False, verify=False):
    logs = find_logs(sd)
    print(f"SD: {sd}  ログ {len(logs)} 個 → {out_root}")
    n_new = n_skip = n_csv = n_err = 0
    for src, rel in logs:
        dest = dest_path(out_root, rel)
        try:
            size = src.stat().st_size
            same = already_imported(src, dest, verify)
        except OSError as e:
            print(f"[error] {src}: 読めない ({e})", file=sys.stderr)
            n_err += 1
            continue
        if dry_run:
            print(f"[{'skip' if same else 'new '}] {rel} ({size} bytes)")
            continue
        saved = None
        if not same:
            try:
                data = src.read_bytes()
            except OSError as e:
                print(f"[error] {src}: 読めない ({e})", file=sys.stderr)
                n_err += 1
                continue
            saved = get_log.save_file(out_root, rel, data)  # 全部比べて同じなら None (起きないはず)
        if saved is None:
            n_skip += 1  # 前に取り込んだもの (.csv がなければ作る)
            if dest.suffix.lower() != ".bin" or dest.with_suffix(".csv").exists():
                continue
        else:
            dest = saved
            n_new += 1
            print(f"[saved] {dest.relative_to(out_root)} ({len(data)} bytes)")
        if dest.suffix.lower() == ".bin":
            try:
                csv_path = get_log.ylog_to_csv(dest)
                n_csv += 1
                print(f"   → {csv_path.name} ({get_log.ylog_summary(dest)})")
            except (ValueError, struct.error) as e:
                print(f"[warn] {dest.name}: CSV にできなかった ({e})", file=sys.stderr)
                n_err += 1
    if not dry_run:
        print(f"新しく取り込んだ {n_new} 個、取り込み済みで飛ばした {n_skip} 個、CSV を作った {n_csv} 個"
              + (f"、失敗 {n_err} 個" if n_err else ""))
    return n_err == 0


def main():
    ap = argparse.ArgumentParser(description="Import yuho logs from an SD card inserted in the PC.")
    ap.add_argument("drive", nargs="?", help="SD カードのドライブ (例: D:)。省くと探す")
    ap.add_argument("--out", default=str(ROOT / "logs"), help="取り込む先 (既定: リポジトリの logs/)")
    ap.add_argument("--wait", action="store_true", help="SD カードが見つかるまで待つ")
    ap.add_argument("--dry-run", action="store_true", help="取り込むものを表示するだけ")
    ap.add_argument("--verify", action="store_true", help="取り込み済みかを、中身を全部読んで比べる (遅い)")
    args = ap.parse_args()

    sd, why = find_sd(args.drive)
    if sd is None and args.wait:
        print("SD カードを待っている... (Ctrl+C でやめる)")
        try:
            while sd is None:
                time.sleep(1.0)
                sd, why = find_sd(args.drive)
        except KeyboardInterrupt:
            return 1
    if sd is None:
        print(f"[error] {why}", file=sys.stderr)
        return 1
    ok = import_logs(sd, Path(args.out), args.dry_run, args.verify)
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
