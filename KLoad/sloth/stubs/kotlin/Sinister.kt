// Test stubs for the parts of Sinister that SlothTeamCodeLoader.kt touches.
package dev.frozenmilk.sinister

import dev.frozenmilk.sinister.loaders.SlothClassLoader
import dev.frozenmilk.sinister.loading.LoadEvent
import java.util.function.Consumer

class Root { fun pinned(path: String): Class<*>? = null }
class Search { fun determineInclusion(name: String) = name.startsWith("org.firstinspires.ftc.teamcode") }

object SinisterImpl {
    val rootLoader = Root()
    val teamCodeSearch = Search()
    val ignoredClasses = listOf<String>()
    val loaded = mutableListOf<String>()
    fun stageLoad(prior: LoadEvent<SlothClassLoader>?, loader: SlothClassLoader, names: List<String>, apply: Consumer<LoadEvent<SlothClassLoader>>) {
        val e = LoadEvent(prior, loader)
        apply.accept(e)
        e.release()
        loaded.add(loader.path)
    }
}
