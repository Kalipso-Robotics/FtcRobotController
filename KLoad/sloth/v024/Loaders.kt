package dev.frozenmilk.sinister.loaders

import dev.frozenmilk.sinister.Root

class SlothClassLoader(val path: String, lib: String, delegate: Root, val classes: List<String>) {
    fun loadClass(name: String?) {}
}
