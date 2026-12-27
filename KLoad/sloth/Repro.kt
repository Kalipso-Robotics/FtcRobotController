// Runs Sloth's own, unchanged SlothTeamCodeLoader.kt on a laptop, against small stubs.
import com.qualcomm.robotcore.util.RobotLog
import dev.frozenmilk.sinister.SinisterImpl
import dev.frozenmilk.sinister.SlothTeamCodeLoader
import org.firstinspires.ftc.robotcore.internal.files.RecursiveFileObserver
import java.io.ByteArrayOutputStream
import java.io.File
import java.util.zip.ZipEntry
import java.util.zip.ZipOutputStream
import kotlin.concurrent.thread
import kotlin.system.exitProcess

val dir = File(System.getProperty("first.folder"), "dairy/sloth")

fun jar(): ByteArray {
    val b = ByteArrayOutputStream()
    ZipOutputStream(b).use { it.putNextEntry(ZipEntry("classes.dex")); it.write(ByteArray(5000) { i -> i.toByte() }) }
    return b.toByteArray()
}

fun check(what: String, ok: Boolean) {
    println((if (ok) "SLOTH BUG SHOWN  " else "NOT REPRODUCED   ") + what)
    if (!ok) exitProcess(1)
}

fun start(): Throwable? = try { SlothTeamCodeLoader.hashCode(); null } catch (e: Throwable) { e }

fun main(a: Array<String>) {
    dir.mkdirs()
    File(dir, "hash").writeText("same-app")
    val good = jar()
    when (a[0]) {
        "restart" -> {
            // A good load from before, and a newer upload that was cut off when the Wi-Fi or power went.
            val old = File(dir, "100.jar").apply { writeBytes(good); setLastModified(1_000_000_000_000) }
            File(dir, "200.jar").apply { writeBytes(good.copyOf(good.size / 2)); setLastModified(1_100_000_000_000) }
            val e = start()
            check("a cut-off upload makes the next app start throw (${e?.cause ?: e})", e != null)
            check("and the last good jar was deleted first", !old.exists())
        }
        "restart-again" -> check("and it throws again at every later start", start() != null)
        "slow" -> {
            start()
            // The robot is told about the file when it appears, not when it is complete.
            val f = File(dir, "300.jar").apply { writeBytes(good.copyOf(good.size / 2)) }
            val rest = thread { Thread.sleep(3200); f.writeBytes(good) }
            SlothTeamCodeLoader.onEvent(RecursiveFileObserver.CREATE, f)
            val error = RobotLog.lastError
            rest.join()
            check("an upload that takes over 2.5 s is given up on", error != null && error.contains("Unable to open DexFile"))
            check("and finishing it is never noticed (it does not watch CLOSE_WRITE)",
                RecursiveFileObserver.mask and RecursiveFileObserver.CLOSE_WRITE == 0 && !SinisterImpl.loaded.contains(f.absolutePath))
        }
    }
}
