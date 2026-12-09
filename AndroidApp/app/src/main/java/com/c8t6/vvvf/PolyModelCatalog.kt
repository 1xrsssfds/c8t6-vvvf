package com.c8t6.vvvf

import android.content.Context

/**
 * Reads the poly_model.h/.c files bundled as assets from the firmware source
 * tree. The client does not reinterpret or refit the data: bank IDs, angles
 * per quadrant and segment counts come directly from the compiled model.
 */
object PolyModelCatalog {

    private val ENUM_BODY = Regex("enum\\s*\\{(.*?)\\}", setOf(RegexOption.DOT_MATCHES_ALL))
    private val ENUM_ENTRY = Regex("([A-Za-z_][A-Za-z0-9_]*)\\s*=\\s*(\\d+)")
    private val MODEL = Regex(
        "const\\s+PolyModel_t\\s+model_([A-Za-z0-9_]+)\\s*=\\s*\\{\\s*" +
            "([-+0-9.eE]+)f\\s*,\\s*([-+0-9.eE]+)f\\s*,\\s*(\\d+)\\s*,\\s*(\\d+)\\s*,\\s*(\\d+)",
        setOf(RegexOption.DOT_MATCHES_ALL)
    )
    private val MODEL_REFERENCE = Regex("\\{\\s*\\d+\\s*,\\s*\\d+\\s*,\\s*&model_([A-Za-z0-9_]+)\\s*\\}")

    fun load(context: Context): List<ChmBank> {
        val header = context.assets.open("poly_model.h").bufferedReader().use { it.readText() }
        val source = context.assets.open("poly_model.c").bufferedReader().use { it.readText() }

        val bankEnum = ENUM_BODY.find(header)?.groupValues?.get(1) ?: return emptyList()
        val ids = ENUM_ENTRY.findAll(bankEnum)
            .associate { it.groupValues[1] to it.groupValues[2].toInt() }

        val models = MODEL.findAll(source).associate { match ->
            val name = match.groupValues[1]
            name to ChmBank(
                id = -1,
                name = name,
                anglesPerQuadrant = match.groupValues[4].toInt(),
                segmentsPerHalf = match.groupValues[5].toInt(),
                modulationMin = match.groupValues[2].toDoubleOrNull() ?: 0.0,
                modulationMax = match.groupValues[3].toDoubleOrNull() ?: 1.0
            )
        }

        val ordered = ArrayList<ChmBank>()
        if (ids.isNotEmpty()) {
            for ((name, id) in ids.entries.sortedBy { it.value }) {
                models[name]?.copy(id = id)?.let { ordered.add(it) }
            }
        } else {
            val names = MODEL_REFERENCE.findAll(source)
                .map { it.groupValues[1] }
                .distinct()
                .toList()
            names.forEachIndexed { index, name ->
                models[name]?.copy(id = index)?.let { ordered.add(it) }
            }
        }
        return ordered.sortedBy { it.id }
    }
}
