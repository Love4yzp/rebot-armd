"""Artifact stamping, ELF `.rebot.qual` parsing, and fail-closed deb verification."""
from __future__ import annotations

import glob, hashlib, io, os, re, shutil, struct, subprocess, tarfile
from pathlib import Path
from typing import Dict, Tuple

SHA256_RE, MD5_RE, COMMIT_RE = re.compile(r"^[0-9a-f]{64}$"), re.compile(r"^[0-9a-f]{32}$"), re.compile(r"^[0-9a-f]{40}$")
RUN_ID_RE, STAMP_SECTION = re.compile(r"^[A-Za-z0-9._-]+$"), b".rebot.qual"


def validate_hex(digest: str, kind: str) -> str:
    pat = SHA256_RE if kind == "sha256" else MD5_RE if kind == "md5" else COMMIT_RE
    if not isinstance(digest, str) or not pat.match(digest):
        raise ValueError(f"invalid {kind} digest: {digest!r}")
    return digest


def file_digests(path: Path) -> Tuple[str, str, int]:
    if not path.is_file() or path.is_symlink():
        raise ValueError(f"artifact must be a regular file: {path}")
    size = path.stat().st_size
    if size <= 0:
        raise ValueError(f"artifact is empty: {path}")
    data = path.read_bytes()
    return validate_hex(hashlib.sha256(data).hexdigest(), "sha256"), validate_hex(hashlib.md5(data).hexdigest(), "md5"), size


def tree_sha256(root: Path, *, skip_pycache: bool = False) -> str:
    if not root.is_dir():
        raise ValueError(f"directory does not exist: {root}")
    entries = [(p.relative_to(root).as_posix(), hashlib.sha256(p.read_bytes()).hexdigest())
               for p in sorted(root.rglob("*"))
               if p.is_file() and not p.is_symlink() and not (skip_pycache and ("__pycache__" in p.relative_to(root).parts or p.suffix == ".pyc"))]
    if not entries:
        raise ValueError(f"directory has no regular files: {root}")
    return validate_hex(hashlib.sha256("".join(f"{d}  {r}\n" for r, d in entries).encode()).hexdigest(), "sha256")


def format_stamp(commit: str, run_id: str) -> bytes:
    validate_hex(commit, "commit")
    if not RUN_ID_RE.match(run_id):
        raise ValueError(f"invalid run_id: {run_id!r}")
    return f"commit={commit}\nrun_id={run_id}\n".encode("utf-8")


def write_qual_stamp_obj(out_path: Path, commit: str, run_id: str) -> Path:
    payload, shstrtab = format_stamp(commit, run_id), b"\x00" + STAMP_SECTION + b"\x00.shstrtab\x00"
    qual_off, shstr_off = 64, 64 + len(payload)
    shoff = (shstr_off + len(shstrtab) + 7) & ~7
    ehdr = struct.pack("<16sHHIQQQIHHHHHH", b"\x7fELF\x02\x01\x01" + b"\x00" * 9, 1, 243, 1, 0, 0, shoff, 0x0005, 64, 0, 0, 64, 3, 2)
    sh = (struct.pack("<IIQQQQIIQQ", 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)
          + struct.pack("<IIQQQQIIQQ", 1, 1, 0, 0, qual_off, len(payload), 0, 0, 1, 0)
          + struct.pack("<IIQQQQIIQQ", 2 + len(STAMP_SECTION), 3, 0, 0, shstr_off, len(shstrtab), 0, 0, 1, 0))
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_bytes(ehdr + payload + shstrtab + b"\x00" * (shoff - shstr_off - len(shstrtab)) + sh)
    return out_path


def find_objcopy(rustc_sysroot: str, path_env: str) -> str:
    for cand in sorted(glob.glob(f"{rustc_sysroot}/lib/rustlib/*/bin/llvm-objcopy")):
        if os.access(cand, os.X_OK):
            return cand
    for name in ("llvm-objcopy", "objcopy"):
        if found := shutil.which(name, path=path_env):
            return found
    raise RuntimeError("no objcopy/llvm-objcopy found to stamp rebot-vision ELF")


def read_elf_qual_stamp(elf_path: Path) -> Tuple[str, str]:
    data = elf_path.read_bytes()
    if len(data) < 64 or data[:4] != b"\x7fELF" or data[5] != 1 or data[4] not in (1, 2):
        raise ValueError(f"not a little-endian ELF32/64 binary: {elf_path}")
    sh_fmt, hdr_fmt, hdr_off = ("<IIQQQQIIQQ", "<Q10xHHH", 40) if data[4] == 2 else ("<IIIIIIIIII", "<I10xHHH", 32)
    shoff, shent, shnum, shstr = struct.unpack_from(hdr_fmt, data, hdr_off)
    if shnum == 0 or shstr >= shnum or shoff + shnum * shent > len(data):
        raise ValueError(f"invalid ELF section table: {elf_path}")
    sh_s = struct.unpack_from(sh_fmt, data, shoff + shstr * shent)
    strtab = data[sh_s[4] : sh_s[4] + sh_s[5]]
    for i in range(shnum):
        hdr = struct.unpack_from(sh_fmt, data, shoff + i * shent)
        end = strtab.find(b"\x00", hdr[0])
        if end != -1 and strtab[hdr[0] : end] == STAMP_SECTION:
            kv = dict(ln.split("=", 1) for ln in data[hdr[4] : hdr[4] + hdr[5]].decode("utf-8").strip().splitlines() if "=" in ln)
            commit, run_id = validate_hex(kv.get("commit", ""), "commit"), kv.get("run_id", "")
            if not RUN_ID_RE.match(run_id):
                raise ValueError(f"invalid run_id in {elf_path}: {run_id!r}")
            return commit, run_id
    raise ValueError(f"missing {STAMP_SECTION.decode()} section in {elf_path}")


def stamp_elf_copy(src: Path, dst: Path, commit: str, run_id: str, objcopy_bin: str, env: Dict[str, str]) -> str:
    dst.parent.mkdir(parents=True, exist_ok=True)
    sf = dst.parent / f".{dst.name}.qual_stamp"
    sf.write_bytes(format_stamp(commit, run_id))
    try:
        subprocess.run([objcopy_bin, "--add-section", f"{STAMP_SECTION.decode()}={sf}",
                        "--set-section-flags", f"{STAMP_SECTION.decode()}=readonly", str(src), str(dst)],
                       env=env, check=True, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    finally:
        sf.unlink(missing_ok=True)
    os.chmod(dst, 0o755)
    if read_elf_qual_stamp(dst) != (commit, run_id):
        raise ValueError(f"stamped ELF verification mismatch in {dst}")
    return file_digests(dst)[0]


def stamp_deb_control(raw_deb: Path, out_deb: Path, work_dir: Path, commit: str, run_id: str, env: Dict[str, str]) -> None:
    stage = work_dir / "restamp_stage"
    shutil.rmtree(stage, ignore_errors=True)
    subprocess.run(["dpkg-deb", "-R", str(raw_deb), str(stage)], env=env, check=True, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
    ctrl = stage / "DEBIAN/control"
    lines = [ln for ln in ctrl.read_text(encoding="utf-8").splitlines(keepends=True) if not ln.startswith(("X-Rebot-Qual-Commit:", "X-Rebot-Qual-Run-Id:"))]
    idx = next((i for i, ln in enumerate(lines) if ln.startswith("Description:")), len(lines))
    ctrl.write_text("".join(lines[:idx] + [f"X-Rebot-Qual-Commit: {commit}\n", f"X-Rebot-Qual-Run-Id: {run_id}\n"] + lines[idx:]), encoding="utf-8")
    out_deb.parent.mkdir(parents=True, exist_ok=True)
    subprocess.run(["dpkg-deb", "-Zgzip", "--root-owner-group", "--build", str(stage), str(out_deb)], env=env, check=True, stdout=subprocess.PIPE, stderr=subprocess.PIPE)


def _extract_member(deb: Path, member: str, out: Path, env: Dict[str, str]) -> None:
    proc = subprocess.run(["dpkg-deb", "--fsys-tarfile", str(deb)], env=env, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
    if proc.returncode != 0:
        raise RuntimeError(f"dpkg-deb --fsys-tarfile failed: {proc.stderr.decode('utf-8', 'replace')}")
    with tarfile.open(fileobj=io.BytesIO(proc.stdout), mode="r:") as tf:
        want = {member, member.lstrip("./")}
        info = next((m for m in tf.getmembers() if m.name in want or m.name.lstrip("./") in want), None)
        if info is None or not info.isfile() or info.size <= 0 or (src := tf.extractfile(info)) is None:
            raise ValueError(f"missing or empty {member} in {deb}")
        out.write_bytes(src.read())


def verify_and_publish_deb(out_raw_dir: Path, final_out_dir: Path, evidence_dir: Path, work_dir: Path,
                           deb_name: str, deb_version: str, commit: str, run_id: str,
                           armd_out: Path, vision_out: Path, env: Dict[str, str]) -> Dict[str, object]:
    raw_debs, expected_raw = sorted(out_raw_dir.glob("*.deb")), out_raw_dir / deb_name
    if len(raw_debs) != 1 or raw_debs[0] != expected_raw:
        raise ValueError(f"expected single .deb {expected_raw}, found {[str(p) for p in raw_debs]}")
    file_digests(expected_raw)
    final_deb, ev_deb = final_out_dir / deb_name, evidence_dir / deb_name
    stamp_deb_control(expected_raw, final_deb, work_dir, commit, run_id, env)
    out_sha = file_digests(final_deb)[0]
    shutil.copyfile(final_deb, ev_deb)
    ev_sha, ev_md5, ev_size = file_digests(ev_deb)
    if ev_sha != out_sha:
        raise ValueError(f"copied .deb sha256 mismatch: {ev_sha} != {out_sha}")
    fields = tuple(subprocess.check_output(["dpkg-deb", "-f", str(ev_deb), f], env=env, text=True).strip()
                   for f in ("Version", "X-Rebot-Qual-Commit", "X-Rebot-Qual-Run-Id"))
    if fields != (deb_version, commit, run_id):
        raise ValueError(f"deb control Version/stamp mismatch: {fields}")
    ext_dir = work_dir / "extracted"; ext_dir.mkdir(parents=True, exist_ok=True)
    ext_armd, ext_vision = ext_dir / "armd", ext_dir / "rebot-vision"
    _extract_member(ev_deb, "./usr/bin/armd", ext_armd, env); _extract_member(ev_deb, "./usr/bin/rebot-vision", ext_vision, env)
    if read_elf_qual_stamp(ext_armd) != (commit, run_id) or read_elf_qual_stamp(ext_vision) != (commit, run_id):
        raise ValueError("extracted binary ELF stamp mismatch")
    armd_sha, armd_md5, armd_size = file_digests(ext_armd)
    vis_sha, vis_md5, vis_size = file_digests(ext_vision)
    if armd_sha != file_digests(armd_out)[0]:
        raise ValueError(f"packaged armd sha256 ({armd_sha}) != compiler output")
    if vis_sha != file_digests(vision_out)[0]:
        raise ValueError(f"packaged rebot-vision sha256 ({vis_sha}) != compiler output")
    for fn, body in (("deb.sha256", f"{ev_sha}  {deb_name}\n"), ("deb.md5", f"{ev_md5}  {deb_name}\n"),
                     ("armd.sha256", f"{armd_sha}  armd\n"), ("armd.md5", f"{armd_md5}  armd\n"), ("rebot-vision.sha256", f"{vis_sha}  rebot-vision\n")):
        (evidence_dir / fn).write_text(body, encoding="utf-8")
    return {"deb_path": str(ev_deb), "deb_size_bytes": ev_size, "deb_sha256": ev_sha, "deb_md5": ev_md5,
            "armd_source": "extracted_from_deb:./usr/bin/armd", "armd_size_bytes": armd_size, "armd_sha256": armd_sha, "armd_md5": armd_md5,
            "vision_source": "extracted_from_deb:./usr/bin/rebot-vision", "vision_size_bytes": vis_size, "vision_sha256": vis_sha, "vision_md5": vis_md5,
            "stamps_verified": {"commit": commit, "run_id": run_id}}
