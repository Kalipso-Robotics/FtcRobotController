// New in Gradle 9. Only on Sloth's error paths, which this test does not reach.
package org.gradle.process

class ProcessExecutionException(message: String) : RuntimeException(message)
