// Runs Sloth 0.2.4's own, unchanged SlothTeamCodeLoader.kt and handleDex, against small stubs.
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
val live = File(dir, "loaded.jar")

fun jar(): ByteArray {
    val b = ByteArrayOutputStream()
    ZipOutputStream(b).use { it.putNextEntry(ZipEntry("classes.dex")); it.write(ByteArray(5000) { i -> i.toByte() }) }
    return b.toByteArray()
}

fun check(what: String, ok: Boolean) {
    println((if (ok) "SLOTH BUG SHOWN  " else "NOT REPRODUCED   ") + what)
    if (!ok) exitProcess(1)
}

fun main(a: Array<String>) {
    dir.mkdirs()
    val good = jar()
    if (a[0] == "push") {
        live.writeBytes(good)
        SlothTeamCodeLoader.hashCode()
        // adb push makes the file and is cut off. The robot is told as soon as the file exists.
        val f = File(dir, "to_load.jar").apply { writeBytes(good.copyOf(good.size / 2)) }
        thread(isDaemon = true) { SlothTeamCodeLoader.onEvent(RecursiveFileObserver.CREATE, f) }
        Thread.sleep(1000)
        check("a cut-off push replaced the good loaded.jar", live.length() == good.size / 2L)
        exitProcess(0)
    }
    // Every later app start. Sloth loads this object while the app starts.
    val start = thread(isDaemon = true) { SlothTeamCodeLoader.hashCode() }
    start.join(4000)
    check("app start ${a[1]} never gets past the cut-off loaded.jar (still stuck after 4 s)", start.isAlive && SinisterImpl.loaded.isEmpty())
    if (a[1] == "2") {
        live.writeBytes(good)
        start.join(4000)
        println("                 only a good loaded.jar put there by hand frees it: ${!start.isAlive}")
    }
    exitProcess(0)
}
