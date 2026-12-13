#pragma once

#include <TopoDS_Shape.hxx>
#include <gp_Vec.hxx>
#include <cstddef>
#include <vector>

namespace translation_dedup {

enum class Status {
    Representative,
    Duplicate,
    Unresolved  // Kept separately: unusable input or inconclusive candidate test.
};

struct Match {
    std::size_t representative;   // Index in the original vector.
    gp_Vec translation;           // representative + translation = input
    Status status;
};

// For finite, valid geometric B-reps; solids must bound finite material.
// Compares occupied geometry, ignoring traversal order and face winding.
// tolerance is in model length units. OCCT booleans also use B-rep tolerances.
// Empty/null/unbounded shapes are kept separately. Input order selects the
// earliest confirmed representative. Approximate equality is not transitive.
std::vector<Match> deduplicate(const std::vector<TopoDS_Shape>& shapes,
                               double tolerance = 1.e-6);

} // namespace translation_dedup
