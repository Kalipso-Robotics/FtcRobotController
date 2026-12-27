package dev.frozenmilk.sinister.loading

annotation class Preload

/** Test stub. An event that already ran can't be cancelled. */
class LoadEvent<L>(val prior: LoadEvent<L>?, val loader: L) {
    var stage = "staged"
    private val before = mutableListOf<() -> Unit>()
    private val after = mutableListOf<() -> Unit>()
    private val onUnload = mutableListOf<() -> Unit>()
    fun cancel(): LoadEvent<L>? = null
    fun afterCancel(f: () -> Unit) = this
    fun beforeRelease(f: () -> Unit) = apply { before.add(f) }
    fun afterRelease(f: () -> Unit) = apply { after.add(f) }
    fun beforeUnload(f: () -> Unit) = this
    fun afterUnload(f: () -> Unit) = apply { onUnload.add(f) }
    fun release() { before.forEach { it() }; stage = "released"; after.forEach { it() } }
    fun unload() { onUnload.forEach { it() } }
}
