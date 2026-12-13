#pragma once

#include <TopoDS_Shape.hxx>
#include <vector>
#include <cstddef>

// OCCT 7.5 / C++17. No mutation of the input BRep is intended.
// Only translations are introduced. Uncertain matches retain the input shape.
class ShapeDeduplicator
{
public:
    struct Statistics
    {
        std::size_t inputCount = 0, mergedCount = 0;
        std::size_t skippedMeshed = 0, skippedPrecision = 0;
        std::size_t largestSignatureBytes = 0; // logical payload, not process RSS
        std::size_t skippedLimit = 0;
        bool memoryFallback = false;
        double elapsedMs = 0;
    };

    // Pre-meshed inputs are preserved. Outputs share the original representative
    // topology. Do not mesh or mutate individual instances concurrently.
    static std::vector<TopoDS_Shape> Execute(const std::vector<TopoDS_Shape>& input,
                                             double tolerance = 1e-7);
    static std::vector<TopoDS_Shape> Execute(const std::vector<TopoDS_Shape>& input, double tolerance,
                                             Statistics* stats);

    // Writes mesh caches visible through all aliases, including input shapes.
    // Caller must exclude other writers. Returns the number of unique non-null roots.
    static std::size_t MeshUnique(const std::vector<TopoDS_Shape>& shapes, double linear, double angular,
                                  bool parallel = true);
};

inline std::vector<TopoDS_Shape> DeduplicateShapes(const std::vector<TopoDS_Shape>& input,
                                                   double tolerance = 1e-7)
{
    return ShapeDeduplicator::Execute(input, tolerance);
}
