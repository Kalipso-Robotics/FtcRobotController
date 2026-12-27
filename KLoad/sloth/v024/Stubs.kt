// Test stubs for the parts of Sinister that Sloth 0.2.4's SlothTeamCodeLoader.kt touches.
package dev.frozenmilk.sinister

import dev.frozenmilk.sinister.loaders.SlothClassLoader
import dev.frozenmilk.sinister.loading.LoadEvent

class Root { fun pinned(path: String): Class<*>? = null }
class Search { fun determineInclusion(name: String) = name.startsWith("org.firstinspires.ftc.teamcode") }

object SinisterImpl {
    val rootLoader = Root()
    val teamCodeSearch = Search()
    val ignoredClasses = listOf<String>()
    val loaded = mutableListOf<String>()
    fun stageLoad(loader: SlothClassLoader, names: List<String>, setUp: (LoadEvent<SlothClassLoader>) -> Unit) {
        val e = LoadEvent<SlothClassLoader>(null, loader)
        setUp(e)
        e.release()
        loaded.add(loader.path)
    }
}
