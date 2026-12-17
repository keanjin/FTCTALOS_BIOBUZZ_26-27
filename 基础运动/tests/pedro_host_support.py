"""Call configure() before a host runner starts javac/java; import has no side effects.

configure() returns the real core jar Path and sets CLASSPATH/JAVA_TOOL_OPTIONS
only in this Python process (and its future children). Do not run Gradle from
this configured test process. Agent build products stay in Hermes scratch.
Requires JDK 25 here; it uses the standard Class-File API because internal ASM
is absent. The requested legacy export is retained and produces a JVM warning.
"""
from functools import cache
import os
from pathlib import Path
import subprocess
import tempfile
import zipfile

HERE = Path(__file__).resolve().parent
JDK = Path("E:/Androidstuidio/jbr/bin")
SCRATCH = Path("C:/Users/lenovo/AppData/Local/hermes/cache/scratch")
EXPORT = "--add-exports=java.base/jdk.internal.org.objectweb.asm=ALL-UNNAMED"


@cache
def configure() -> Path:
    """Enable real Pedro 2.0.5 plus virtual time for this test runner's JVMs."""
    gradle = Path(os.environ.get("GRADLE_USER_HOME", Path.home() / ".gradle"))
    cached = gradle / "caches/modules-2/files-2.1/com.pedropathing/core/2.0.5"
    jars = sorted(cached.glob("*/core-2.0.5.jar"))
    core = jars[0] if jars else SCRATCH / "pedro-v205-research/core-2.0.5.jar"
    with zipfile.ZipFile(core) as jar:
        for entry in ("com/pedropathing/follower/Follower.class",
                      "com/pedropathing/control/PIDFController.class"):
            if entry not in jar.namelist():
                raise ValueError(f"Not a Pedro core 2.0.5 jar: {core}")

    SCRATCH.mkdir(parents=True, exist_ok=True)
    work = Path(tempfile.mkdtemp(prefix="pedro-host-agent-", dir=SCRATCH))
    classes = work / "classes"
    classes.mkdir()
    build_env = os.environ.copy()
    build_env.pop("JAVA_TOOL_OPTIONS", None)  # Never inject a previous test agent into its own build.
    built = subprocess.run([str(JDK / "javac.exe"), EXPORT, "-encoding", "UTF-8",
                            "-d", str(classes), str(HERE / "PedroClockAgent.java")],
                           env=build_env, capture_output=True, text=True,
                           encoding="utf-8", errors="replace")
    if built.returncode:
        raise RuntimeError("Pedro clock agent compilation failed:\n" + built.stdout + built.stderr)
    agent = work / "pedro-clock-agent.jar"
    with zipfile.ZipFile(agent, "w") as jar:
        jar.writestr("META-INF/MANIFEST.MF",
                     "Manifest-Version: 1.0\r\nPremain-Class: PedroClockAgent\r\n\r\n")
        for source in sorted(classes.rglob("*.class")):
            jar.write(source, source.relative_to(classes).as_posix())

    os.environ["CLASSPATH"] = str(core) + os.pathsep + os.environ.get("CLASSPATH", ".")
    options = os.environ.get("JAVA_TOOL_OPTIONS", "")
    os.environ["JAVA_TOOL_OPTIONS"] = f'{options} {EXPORT} "-javaagent:{agent}={core}"'.strip()
    return core
