import argparse
import os
import re
import shutil
import subprocess
import sys
import zipfile
from pathlib import Path


def parse_version_tuple(name):
    parts = [int(x) for x in re.findall(r"\d+", name)]
    return tuple(parts) if parts else (0,)


def find_android_sdk(explicit_sdk=None):
    candidates = []
    if explicit_sdk:
        candidates.append(Path(explicit_sdk))
    for env_key in ("ANDROID_HOME", "ANDROID_SDK_ROOT"):
        val = os.environ.get(env_key)
        if val:
            candidates.append(Path(val))
    candidates.append(Path.home() / "AppData" / "Local" / "Android" / "Sdk")
    candidates.append(Path.home() / "AppData/Local/Android/Sdk")

    for cand in candidates:
        if cand.exists() and (cand / "build-tools").exists() and (cand / "platforms").exists():
            return cand.resolve()
    return None


def find_jdk_bin(explicit_jdk=None):
    candidates = []
    if explicit_jdk:
        p = Path(explicit_jdk)
        candidates.append(p / "bin" if (p / "bin").exists() else p)

    candidates.extend([
        Path(r"C:\Program Files\Android\Android Studio\jbr\bin"),
        Path(r"C:\Program Files\Android\Android Studio\jre\bin"),
    ])

    java_home = os.environ.get("JAVA_HOME")
    if java_home:
        candidates.append(Path(java_home) / "bin")

    for base in (
        Path(r"C:\Program Files\Eclipse Foundation"),
        Path(r"C:\Program Files\Eclipse Adoptium"),
        Path(r"C:\Program Files\Java"),
        Path(r"C:\Program Files\Microsoft"),
    ):
        if base.exists():
            for child in sorted(base.iterdir(), reverse=True):
                if (child / "bin").exists():
                    candidates.append(child / "bin")

    javac_in_path = shutil.which("javac")
    if javac_in_path:
        candidates.append(Path(javac_in_path).resolve().parent)

    exe_suffix = ".exe" if os.name == "nt" else ""
    for bdir in candidates:
        javac = bdir / f"javac{exe_suffix}"
        java = bdir / f"java{exe_suffix}"
        keytool = bdir / f"keytool{exe_suffix}"
        if javac.exists() and java.exists() and keytool.exists():
            return bdir.resolve()
    return None


def pick_build_tools(sdk_dir):
    bt_root = sdk_dir / "build-tools"
    versions = sorted(
        (d for d in bt_root.iterdir() if d.is_dir()),
        key=lambda d: parse_version_tuple(d.name),
        reverse=True,
    )
    for d in versions:
        aapt2 = d / ("aapt2.exe" if os.name == "nt" else "aapt2")
        d8 = d / ("d8.bat" if os.name == "nt" else "d8")
        zipalign = d / ("zipalign.exe" if os.name == "nt" else "zipalign")
        apksigner = d / ("apksigner.bat" if os.name == "nt" else "apksigner")
        if aapt2.exists() and d8.exists() and zipalign.exists() and apksigner.exists():
            return d, aapt2, d8, zipalign, apksigner
    raise RuntimeError(f"No complete build-tools directory found in {bt_root}")


def pick_android_jar(sdk_dir, preferred_api=33):
    plat_root = sdk_dir / "platforms"
    candidates = []
    for d in plat_root.iterdir():
        if not d.is_dir():
            continue
        jar = d / "android.jar"
        if not jar.exists():
            continue
        m = re.fullmatch(r"android-(\d+)", d.name)
        if m:
            candidates.append((int(m.group(1)), jar))
    if not candidates:
        raise RuntimeError(f"No android.jar found in {plat_root}")
    for api, jar in candidates:
        if api == preferred_api:
            return api, jar
    candidates.sort(key=lambda item: item[0], reverse=True)
    return candidates[0]


def run_step(cmd, env=None, cwd=None):
    str_cmd = [str(c) for c in cmd]
    print("[build_apk]", " ".join(str_cmd))
    res = subprocess.run(str_cmd, env=env, cwd=cwd, capture_output=True, text=True)
    if res.stdout.strip():
        print(res.stdout.strip())
    if res.returncode != 0:
        if res.stderr.strip():
            print(res.stderr.strip(), file=sys.stderr)
        raise RuntimeError(f"Command failed (rc={res.returncode}): {' '.join(str_cmd)}")
    return res


def add_dex_to_apk(unsigned_apk, dex_dir):
    dex_files = sorted(dex_dir.glob("*.dex"))
    if not dex_files:
        raise RuntimeError(f"No .dex files found in {dex_dir}")
    with zipfile.ZipFile(unsigned_apk, "a", compression=zipfile.ZIP_DEFLATED) as zf:
        for dex in dex_files:
            zf.write(dex, arcname=dex.name)


def build_debug_apk(app_dir=None, sdk_dir=None, jdk_bin=None, output_apk=None):
    app_root = Path(app_dir).resolve() if app_dir else Path(__file__).resolve().parent
    sdk = find_android_sdk(sdk_dir)
    if sdk is None:
        raise RuntimeError("Android SDK not found; set --sdk or ANDROID_HOME")
    jbin = find_jdk_bin(jdk_bin)
    if jbin is None:
        raise RuntimeError("JDK (javac/java/keytool) not found; set --jdk or JAVA_HOME")

    bt_dir, aapt2, d8, zipalign, apksigner = pick_build_tools(sdk)
    api_level, android_jar = pick_android_jar(sdk, preferred_api=33)

    env = os.environ.copy()
    env["JAVA_HOME"] = str(jbin.parent)
    env["PATH"] = str(jbin) + os.pathsep + env.get("PATH", "")

    exe_suffix = ".exe" if os.name == "nt" else ""
    java = jbin / f"java{exe_suffix}"
    javac = jbin / f"javac{exe_suffix}"
    keytool = jbin / f"keytool{exe_suffix}"
    d8_jar = bt_dir / "lib" / "d8.jar"
    apksigner_jar = bt_dir / "lib" / "apksigner.jar"

    build_dir = app_root / "build"
    res_flat_dir = build_dir / "res_flat"
    gen_dir = build_dir / "gen"
    obj_dir = build_dir / "classes"
    dex_dir = build_dir / "dex"

    for d in (res_flat_dir, gen_dir, obj_dir, dex_dir):
        if d.exists():
            shutil.rmtree(d)
        d.mkdir(parents=True, exist_ok=True)

    res_dir = app_root / "res"
    flat_files = []
    if res_dir.exists():
        res_zip = build_dir / "compiled_res.zip"
        if res_zip.exists():
            res_zip.unlink()
        run_step([aapt2, "compile", "--dir", res_dir, "-o", res_zip], env=env)
        flat_files.append(res_zip)

    unsigned_apk = build_dir / "unsigned.apk"
    if unsigned_apk.exists():
        unsigned_apk.unlink()

    link_cmd = [
        aapt2,
        "link",
        "-I",
        android_jar,
        "--manifest",
        app_root / "AndroidManifest.xml",
        "--java",
        gen_dir,
        "--min-sdk-version",
        "28",
        "--target-sdk-version",
        str(min(api_level, 33)),
        "-o",
        unsigned_apk,
    ]
    link_cmd.extend(flat_files)
    run_step(link_cmd, env=env)

    java_sources = sorted((app_root / "src").rglob("*.java"))
    java_sources.extend(sorted(gen_dir.rglob("*.java")))
    if not java_sources:
        raise RuntimeError("No Java source files found")

    javac_cmd = [
        javac,
        "-source",
        "1.8",
        "-target",
        "1.8",
        "-encoding",
        "UTF-8",
        "-classpath",
        android_jar,
        "-d",
        obj_dir,
    ]
    javac_cmd.extend(java_sources)
    run_step(javac_cmd, env=env)

    class_files = sorted(obj_dir.rglob("*.class"))
    if d8_jar.exists():
        d8_cmd = [
            java,
            "-Xmx1024m",
            "-cp",
            d8_jar,
            "com.android.tools.r8.D8",
            "--min-api",
            "28",
            "--lib",
            android_jar,
            "--output",
            dex_dir,
        ]
    else:
        d8_cmd = [
            d8,
            "--min-api",
            "28",
            "--lib",
            android_jar,
            "--output",
            dex_dir,
        ]
    d8_cmd.extend(class_files)
    run_step(d8_cmd, env=env)

    add_dex_to_apk(unsigned_apk, dex_dir)

    aligned_apk = build_dir / "aligned.apk"
    if aligned_apk.exists():
        aligned_apk.unlink()
    run_step([zipalign, "-f", "-p", "4", unsigned_apk, aligned_apk], env=env)

    keystore = build_dir / "debug.keystore"
    if not keystore.exists():
        run_step(
            [
                keytool,
                "-genkeypair",
                "-v",
                "-keystore",
                keystore,
                "-storepass",
                "android",
                "-alias",
                "androiddebugkey",
                "-keypass",
                "android",
                "-keyalg",
                "RSA",
                "-keysize",
                "2048",
                "-validity",
                "10000",
                "-dname",
                "CN=Android Debug,O=Glassline,C=US",
            ],
            env=env,
        )

    final_apk = Path(output_apk).resolve() if output_apk else (build_dir / "pixel8_g2g_capture-debug.apk")
    final_apk.parent.mkdir(parents=True, exist_ok=True)
    if final_apk.exists():
        final_apk.unlink()

    apksigner_prefix = [java, "-jar", apksigner_jar] if apksigner_jar.exists() else [apksigner]
    run_step(
        apksigner_prefix
        + [
            "sign",
            "--v2-signing-enabled",
            "true",
            "--v3-signing-enabled",
            "true",
            "--ks",
            keystore,
            "--ks-pass",
            "pass:android",
            "--ks-key-alias",
            "androiddebugkey",
            "--key-pass",
            "pass:android",
            "--out",
            final_apk,
            aligned_apk,
        ],
        env=env,
    )
    run_step(apksigner_prefix + ["verify", "--verbose", final_apk], env=env)

    return {
        "apk_path": str(final_apk),
        "apk_bytes": final_apk.stat().st_size,
        "sdk_dir": str(sdk),
        "build_tools": bt_dir.name,
        "compile_api": api_level,
        "jdk_bin": str(jbin),
    }


def main(argv=None):
    parser = argparse.ArgumentParser(description="Build debug APK for Pixel 8 Pro Camera2 high-speed G2G capture")
    parser.add_argument("--sdk", default=None, help="Path to Android SDK root")
    parser.add_argument("--jdk", default=None, help="Path to JDK home or bin directory")
    parser.add_argument("--out", default=None, help="Output APK path")
    args = parser.parse_args(argv)

    info = build_debug_apk(sdk_dir=args.sdk, jdk_bin=args.jdk, output_apk=args.out)
    print(f"APK built successfully: {info['apk_path']} ({info['apk_bytes']} bytes)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
