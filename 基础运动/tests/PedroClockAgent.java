import java.lang.instrument.ClassFileTransformer;
import java.lang.instrument.Instrumentation;
import java.lang.classfile.ClassFile;
import java.lang.classfile.ClassTransform;
import java.lang.classfile.Opcode;
import java.lang.classfile.instruction.InvokeInstruction;
import java.lang.constant.ClassDesc;
import java.security.ProtectionDomain;
import java.util.jar.JarFile;

/** Test JVM only: redirect Pedro's wall-clock reads without changing its algorithms. */
public final class PedroClockAgent {
    private static JarFile core;

    public static void premain(String coreJar, Instrumentation instrumentation) throws Exception {
        core = new JarFile(coreJar);
        if (core.getJarEntry("com/pedropathing/follower/Follower.class") == null)
            throw new IllegalArgumentException("Not a Pedro core jar: " + coreJar);
        instrumentation.addTransformer(new ClassFileTransformer() {
            @Override
            public byte[] transform(ClassLoader loader, String name, Class<?> redefining,
                                    ProtectionDomain domain, byte[] bytes) {
                if (name == null || !name.startsWith("com/pedropathing/")) return null;
                // JDK 25 removed internal ASM; its standard Class-File API needs no dependency.
                try {
                    ClassFile classFile = ClassFile.of();
                    return classFile.transformClass(classFile.parse(bytes),
                            ClassTransform.transformingMethodBodies((code, element) -> {
                                if (element instanceof InvokeInstruction call
                                        && call.opcode() == Opcode.INVOKESTATIC
                                        && call.owner().asInternalName().equals("java/lang/System")
                                        && call.type().equalsString("()J")
                                        && (call.name().equalsString("nanoTime")
                                            || call.name().equalsString("currentTimeMillis")))
                                    code.invokestatic(ClassDesc.of("testsupport.PedroClock"),
                                            call.name().stringValue(), call.typeSymbol());
                                else code.with(element);
                            }));
                } catch (RuntimeException | LinkageError failure) {
                    // The JVM ignores transformer exceptions: fail class loading, not back to wall time.
                    System.err.println("Could not redirect Pedro clock in " + name);
                    failure.printStackTrace(System.err);
                    return new byte[0];
                }
            }
        });
        instrumentation.appendToSystemClassLoaderSearch(core);
    }
}
