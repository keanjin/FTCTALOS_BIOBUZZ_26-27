"""Execute the current user Example route through the actual motion lifecycle."""
from pathlib import Path
import re
import subprocess
import tempfile
import unittest
from pedro_host_support import configure

configure()


HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
PACKAGE = ROOT / "TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes"
JAVA_BIN = Path("E:/Androidstuidio/jbr/bin")
SCRATCH = Path("C:/Users/lenovo/AppData/Local/hermes/cache/scratch")


class ExampleTest(unittest.TestCase):
    def test_current_route_uses_motion_lifecycle(self):
        source = (PACKAGE / "Example.java").read_text(encoding="utf-8-sig")
        self.assertRegex(source, r"class\s+Example\s+extends\s+Subcode\b",
                         "Example must inherit the initialized movement methods")
        base = (PACKAGE / "Subcode.java").read_text(encoding="utf-8-sig")
        for key, value in (("START_X_CM", "37"), ("START_Y_CM", "-29"),
                           ("START_HEADING_DEG", "90")):
            source, count = re.subn(rf"(private\s+static\s+final\s+double\s+{key}\s*=\s*)[^;]+;",
                                  rf"\g<1>{value};", source)
            self.assertEqual(count, 1)
        SCRATCH.mkdir(parents=True, exist_ok=True)
        with tempfile.TemporaryDirectory(prefix="ftc-example-", dir=SCRATCH) as folder:
            work = Path(folder)
            (work / "Subcode.java").write_text(base, encoding="utf-8")
            (work / "Example.java").write_text(source, encoding="utf-8")
            (work / "TestExample.java").write_text('''
import org.firstinspires.ftc.teamcode.opmodes.AutoSH2_Red_bailan;
import org.firstinspires.ftc.teamcode.opmodes.Subcode;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import testsupport.Sim;
public class TestExample {
    static class EmptyRoute extends Example {
        boolean entered;
        @Override protected void runPath() throws InterruptedException {
            entered = true;
            super.runPath();
            Sim.routeDone();
        }
    }
    public static void main(String[] args) throws Exception {
        if (Example.class.getSuperclass() != Subcode.class)
            throw new AssertionError("wrong motion base");
        for (var method : Example.class.getDeclaredMethods())
            if (method.getName().equals("runOpMode"))
                throw new AssertionError("Example must not duplicate START / initialization");
        Sim.reset(37, -29, 90);
        EmptyRoute normal = new EmptyRoute();
        normal.runOpMode();
        Sim.assertStopped();
        if (!normal.entered || !Sim.routeFinished)
            throw new AssertionError("current user route did not finish");
        if (Sim.frames.stream().filter(f -> f.afterRoute()).count() < 3)
            throw new AssertionError("no telemetry while waiting for STOP");
        Sim.reset(37, -29, 90);
        Sim.stopped = true;
        EmptyRoute stopped = new EmptyRoute();
        stopped.runOpMode();
        Sim.assertStopped();
        if (stopped.entered || Sim.odo.setCount != 0)
            throw new AssertionError("STOP before START not respected");
        Autonomous registration = Example.class.getAnnotation(Autonomous.class);
        if (registration == null || registration.name().isEmpty())
            throw new AssertionError("missing Driver Station name");
        System.out.println("PASS: actual Example + Subcode; current user route, live telemetry, early STOP");
    }
}
''', encoding="utf-8")
            sources = [str(p) for p in (HERE / "fixtures").rglob("*.java")]
            sources += [str(PACKAGE / "Shooter.java"), str(work / "Example.java"), str(work / "Subcode.java"),
                        str(work / "TestExample.java")]
            subprocess.run([str(JAVA_BIN / "javac.exe"), "-encoding", "UTF-8", "-d", str(work), *sources], check=True)
            result = subprocess.run([str(JAVA_BIN / "java.exe"), "-cp", str(work), "TestExample"],
                                    check=True, capture_output=True, text=True, timeout=15)
            print(result.stdout.strip())


if __name__ == "__main__":
    unittest.main(verbosity=2)

