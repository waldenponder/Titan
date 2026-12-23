#pragma once

#include <clipper2/clipper.h>
#include <filesystem>
#include <map>
#include <string_view>

namespace titan
{
struct GerberDocument
{
    // All positions and lengths are integer nanometres. No parser-owned pointers.
    static constexpr double perMm = 1'000'000;
    using Point = Clipper2Lib::Point64;
    using Paths = Clipper2Lib::Paths64;
    enum class Shape
    {
        Circle,
        Rectangle,
        Obround,
        Polygon,
        Macro
    };
    struct Tool
    {
        Shape shape;
        Paths footprint; // relative to the flash point, holes have negative winding
    };
    struct Feature
    {
        enum class Kind
        {
            Flash,
            Stroke,
            Region
        };
        Kind kind;
        int dCode = 0;
        Point position{}; // flash position
        Paths paths;      // round stroke centre lines, swept rectangles, or region contours
    };
    struct Layer
    {
        std::string name;
        bool clear;
        int columns, rows;
        Point pitch;
        std::vector<Feature> features;
    };
    std::filesystem::path source;
    bool inches = false;
    std::map<int, Tool> tools;
    std::vector<Layer> layers; // exposure order, before step-and-repeat expansion
    Paths copper;              // final filled contours, including holes

    static GerberDocument read(const std::filesystem::path &file);
    static GerberDocument parse(std::string_view text);
    void compose();
};
} // namespace titan
