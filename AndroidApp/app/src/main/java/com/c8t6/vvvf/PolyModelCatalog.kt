package com.c8t6.vvvf

import android.content.Context

/** Reads the exact, unmodified poly_model.h/.c copies bundled from the firmware source tree. */
object PolyModelCatalog {
    fun load(context: Context): List<ChmBank> {
        val header = context.assets.open("poly_model.h").bufferedReader().use { it.readText() }
        val source = context.assets.open("poly_model.c").bufferedReader().use { it.readText() }
        val enumBody = Regex("enum\\s*\\{(.*?)\\}", setOf(RegexOption.DOT_MATCHES_ALL))
            .find(header)?.groupValues?.get(1) ?: return emptyList()
        val ids = Regex("([A-Za-z_][A-Za-z0-9_]*)\\s*=\\s*(\\d+)")
            .findAll(enumBody).associate { it.groupValues[1] to it.groupValues[2].toInt() }
        val models = mutableMapOf<String, ChmBank>()
        val modelPattern = Regex(
            "const\\s+PolyModel_t\\s+model_([A-Za-z0-9_]+)\\s*=\\s*\\{\\s*" +
                "([-+0-9.eE]+)f\\s*,\\s*([-+0-9.eE]+)f\\s*,\\s*(\\d+)\\s*,\\s*(\\d+)\\s*,\\s*(\\d+)",
            setOf(RegexOption.DOT_MATCHES_ALL)
        )
        for (m in modelPattern.findAll(source)) {
            val name = m.groupValues[1]
            models[name] = ChmBank(-1, name, m.groupValues[4].toInt(), m.groupValues[5].toInt(),
                m.groupValues[2].toDoubleOrNull() ?: 0.0,
                m.groupValues[3].toDoubleOrNull() ?: 1.0)
        }
        val fallbackIds = Regex("\\{\\s*\\d+\\s*,\\s*\\d+\\s*,\\s*&model_([A-Za-z0-9_]+)\\s*\\}")
            .findAll(source).map { it.groupValues[1] }.toList()
        val ordered = if (ids.isNotEmpty()) {
            ids.entries.sortedBy { it.value }.mapNotNull { (name, id) -> models[name]?.copy(id = id) }
        } else {
            fallbackIds.distinct().mapIndexedNotNull { index, name -> models[name]?.copy(id = index) }
        }
        return ordered.sortedBy { it.id }
    }
}
