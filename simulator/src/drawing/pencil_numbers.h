#pragma once

namespace drawing::measured {

constexpr const char* kSource = "Archambault, Domino and Bertin, The physics of pencil drawing (2026), doi.org/10.21203/rs.3.rs-10448967/v1, HB on printer paper";
constexpr double kHardnessMPa = 270;
constexpr double kCoveredPerTouchedArea = 6.6;
constexpr double kWornMm3PerNewtonMm = 1.4e-5;
constexpr double kRoughnessExponent = 0.5;

}

namespace drawing::guessed {

constexpr double kHardestNewtons = 50;
constexpr double kSharpFlatRadiusMm = 0.12;
constexpr double kConeRadiusPerHeight = 0.2;
constexpr double kPadStiffnessNewtonsPerMm4 = 600;
constexpr double kGrainStiffnessMPa = 28;
constexpr double kGrainWithinCell = 0.3;
constexpr double kDarkeningPerCoverage = 8.5;
constexpr double kSmearedMm = 0.05;
constexpr double kDustShare = 0.22;
constexpr double kDustLikeContactAtMPa = 3;

constexpr double kLongestGrainMm = 0.1;
constexpr double kToothMm = 0.25;
constexpr double kToothShare = 0.55;
constexpr double kCloudMm = 0.6;
constexpr double kCloudShare = 0.35;
constexpr double kGrainFollowedByTipMm = 0.2;
constexpr double kFibresPerMm2 = 5;
constexpr double kFibreHeight = 0.35;
constexpr double kLowestFibreShare = 0.3;
constexpr double kShortestFibreMm = 0.6;
constexpr double kLongestFibreMm = 2.6;
constexpr double kFibreBend = 0.03;
constexpr double kSpotsHoldUnevenly = 0.65;

constexpr double kTipLongerThanWide = 1.5;
constexpr double kHarderOnOneSide = 0.45;
constexpr double kFaceBumpMm = 0.08;
constexpr double kFaceUnevenness = 0.5;
constexpr double kFaceLastsMm = 1.5;

constexpr double kPaperReflects = 0.88;
constexpr double kGraphiteReflectsOfPaper = 0.07;
constexpr double kGrainShading = 0.15;

}
