#include "GerberDocument.h"
#include <iostream>
#include <stdexcept>

using Doc = titan::GerberDocument;
using namespace Clipper2Lib;
void check(bool ok, const char *msg)
{
    if (!ok)
        throw std::runtime_error(msg);
}

int main()
try
{
    const std::string header = "%FSLAX24Y24*%\n%MOMM*%\n";
    const auto layered = Doc::parse(header + "%ADD10R,4X4*%\n%ADD11R,2X2*%\n%ADD12R,1X1*%\n"
                                             "D10*X010000Y020000D03*%LPC*%\nD11*X010000Y020000D03*"
                                             "%LPD*%\nD12*X010000Y020000D03*M02*");
    check(layered.layers.size() == 3 && layered.layers[1].clear, "layer polarity");
    check(Area(layered.copper) == 13e12, "ordered dark-clear-dark");
    const auto inch = Doc::parse("%FSLAX24Y24*%\n%MOIN*%\n%ADD10C,0.4*%\nD10*X10000Y10000D03*M02*");
    check(inch.inches && GetBounds(inch.copper).left == 20320000, "inch conversion");
    const auto ring = Doc::parse(header + "%ADD10C,4X2*%\nD10*X0Y0D03*M02*");
    check(ring.copper.size() == 2 && std::abs(Area(ring.copper) / 1e12 - 9.425) < 0.04, "annular pad");
    const auto repeat = Doc::parse(header + "%SRX2Y2I2.0J1.0*%\n%ADD10C,0.4*%\nD10*X0Y0D03*%SR*%\nM02*");
    check(repeat.copper.size() == 4 && GetBounds(repeat.copper).Width() == 2400000, "step repeat");
    const auto trace = Doc::parse(header + "%ADD10C,1*%\nD10*X0Y0D02*X30000Y0D01*M02*");
    check(std::abs(Area(trace.copper) / 1e12 - 3.785) < 0.02, "round trace");
    const auto region = Doc::parse(header + "G36*X0Y0D02*X20000Y0D01*X0Y20000D01*X0Y0D01*G37*M02*");
    check(Area(region.copper) == 2e12, "filled region");
    auto x2 = Doc::parse(header + "%TF.FileFunction,Copper,L1,Top*%\n%ADD10C,1*%\nD10*X0Y0D03*M02*");
    check(x2.copper.size() == 1, "X2 attribute");
    auto arc = Doc::parse(header + "%ADD10C,0.4*%\nD10*G75*X10000Y0D02*G03X0Y10000I-10000J0D01*M02*");
    check(std::abs(Area(arc.copper) / 1e12 - 0.754) < 0.02, "quarter circle stroke");
    try
    {
        Doc::parse(header + "X0Y0D03*M02*");
        throw std::logic_error("accepted missing tool");
    }
    catch (const std::runtime_error &)
    {
    }
    try
    {
        Doc::parse(header + "%ADD10C,1*%\nD10*X0Y0D03*%ZZ*%\nM02*");
        throw std::logic_error("accepted partial parse");
    }
    catch (const std::runtime_error &)
    {
    }
    return 0;
}
catch (const std::exception &error)
{
    std::cerr << error.what() << '\n';
    return 1;
}
