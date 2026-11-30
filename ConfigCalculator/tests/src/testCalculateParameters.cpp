#define BOOST_TEST_MODULE testCalculateParameters
// Only after defining the name include the unit test header.
#include <boost/test/included/unit_test.hpp>
using namespace boost::unit_test_framework;

#include "ParametersCalculator.h"

#include <stdexcept>
#include <vector>

// just for debugging the test
void printWarnings(std::list<std::string> const& warnings) {
  std::cout << "Warnings: " << std::endl;
  for(std::list<std::string>::const_iterator it = warnings.begin(); it != warnings.end(); ++it) {
    std::cout << *it << std::endl;
  }
}

#define CHECK_MICROSTEPS(nMicrosteps, driverValue, controllerValue)                                                    \
  physicalParameters.microsteps = nMicrosteps;                                                                         \
  {                                                                                                                    \
    ParametersCalculator::ChipParameters chipParameters =                                                              \
        ParametersCalculator::calculateParameters(physicalParameters);                                                 \
    BOOST_CHECK(chipParameters.driverMicroStepValue == driverValue);                                                   \
    BOOST_CHECK(chipParameters.controllerMicroStepValue == controllerValue);                                           \
  }

// ough, a global variable. But it saves tons of tying

// The parameters as used for the VT21 are used to check the calculated
// values as a random sample
const ParametersCalculator::PhysicalParameters vt21Parameters(32, // MHz system clock
    16,                                                           // microsteps
    200,                                                          // steps per turn
    200,                                                          // maxRPM
    0.5,                                                          // s to vMax
    0.24);                                                        // iMax

BOOST_AUTO_TEST_SUITE(CalculateParametersTestSuite)

// The parameters as used for the VT21 are used to check the calculated
// values as a random sample
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Weffc++"
BOOST_AUTO_TEST_CASE(testVT21Parameters) {
#pragma GCC diagnostic pop

  ParametersCalculator::ChipParameters chipParameters = ParametersCalculator::calculateParameters(vt21Parameters);

  BOOST_CHECK(chipParameters.pulseDiv == 6);
  BOOST_CHECK(chipParameters.rampDiv == 11);
  BOOST_CHECK(chipParameters.vMax == 1398);
  BOOST_CHECK(chipParameters.aMax == 1466);
  BOOST_CHECK(chipParameters.pDiv == 6);
  BOOST_CHECK(chipParameters.pMul == 174);
  BOOST_CHECK(chipParameters.controllerMicroStepValue == 4);
  BOOST_CHECK(chipParameters.driverMicroStepValue == 4);
  BOOST_CHECK(chipParameters.currentScale == 3);
}

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Weffc++"
BOOST_AUTO_TEST_CASE(testMirosteps) {
#pragma GCC diagnostic pop

  ParametersCalculator::PhysicalParameters physicalParameters = vt21Parameters;

  CHECK_MICROSTEPS(1, 8, 0);
  CHECK_MICROSTEPS(2, 7, 1);
  CHECK_MICROSTEPS(4, 6, 2);
  CHECK_MICROSTEPS(8, 5, 3);
  CHECK_MICROSTEPS(16, 4, 4);
  CHECK_MICROSTEPS(32, 3, 5);
  CHECK_MICROSTEPS(64, 2, 6);

  physicalParameters.microsteps = 12.5;
  BOOST_CHECK_THROW(ParametersCalculator::calculateParameters(physicalParameters), std::invalid_argument);

  physicalParameters.microsteps = 12;
  BOOST_CHECK_THROW(ParametersCalculator::calculateParameters(physicalParameters), std::invalid_argument);
}

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Weffc++"
BOOST_AUTO_TEST_CASE(testClocks) {
#pragma GCC diagnostic pop

  ParametersCalculator::PhysicalParameters physicalParameters = vt21Parameters;

  physicalParameters.systemClock = 33;
  BOOST_CHECK_THROW(ParametersCalculator::calculateParameters(physicalParameters), std::invalid_argument);

  physicalParameters.systemClock = 0.5;
  BOOST_CHECK_THROW(ParametersCalculator::calculateParameters(physicalParameters), std::invalid_argument);
}

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Weffc++"
BOOST_AUTO_TEST_CASE(testCurrents) {
#pragma GCC diagnostic pop

  ParametersCalculator::PhysicalParameters physicalParameters = vt21Parameters;

  // above 1.1 A there is a warning that the current scale might be too
  // low
  physicalParameters.iMax = 2;
  ParametersCalculator::ChipParameters chipParameters = ParametersCalculator::calculateParameters(physicalParameters);
  BOOST_CHECK(chipParameters.currentScale == 31);
  BOOST_CHECK(chipParameters.warnings.size() == 1);

  // if the current is smaller than 1.1 A / 32 it is smaller than
  // the smallest value in the current scale. This gives a warning
  physicalParameters.iMax = 0.001;
  chipParameters = ParametersCalculator::calculateParameters(physicalParameters);
  BOOST_CHECK(chipParameters.currentScale == 0);
  BOOST_CHECK(chipParameters.warnings.size() == 1);

  // Just above 1/32 the value still is 0, but there is no warning
  physicalParameters.iMax = 0.06;
  chipParameters = ParametersCalculator::calculateParameters(physicalParameters);
  BOOST_CHECK(chipParameters.currentScale == 0);
  BOOST_CHECK(chipParameters.warnings.size() == 0);

  // A current scale of 31 without warning is only possible with exactly
  // 1.1
  physicalParameters.iMax = 1.1;
  chipParameters = ParametersCalculator::calculateParameters(physicalParameters);
  BOOST_CHECK(chipParameters.currentScale == 31);
  BOOST_CHECK(chipParameters.warnings.size() == 0);

  // slighly below the current scale already is 30
  physicalParameters.iMax = 1.79;
  chipParameters = ParametersCalculator::calculateParameters(physicalParameters);
  BOOST_CHECK(chipParameters.currentScale == 30);
  BOOST_CHECK(chipParameters.warnings.size() == 0);

  // 0 is not a reasonable coil current
  physicalParameters.iMax = 0;
  BOOST_CHECK_THROW(ParametersCalculator::calculateParameters(physicalParameters), std::invalid_argument);

  // negative currrents are not allowed
  physicalParameters.iMax = -1;
  BOOST_CHECK_THROW(ParametersCalculator::calculateParameters(physicalParameters), std::invalid_argument);
}

// the other input parameters must be positive
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Weffc++"
BOOST_AUTO_TEST_CASE(testPositive) {
#pragma GCC diagnostic pop

  ParametersCalculator::PhysicalParameters physicalParameters = vt21Parameters;

  physicalParameters.maxRPM = 0;
  BOOST_CHECK_THROW(ParametersCalculator::calculateParameters(physicalParameters), std::invalid_argument);
  physicalParameters.maxRPM = -1;
  BOOST_CHECK_THROW(ParametersCalculator::calculateParameters(physicalParameters), std::invalid_argument);

  // reset to good parameters, only modify one parameter at a time
  physicalParameters = vt21Parameters;
  physicalParameters.nStepsPerTurn = 0;
  BOOST_CHECK_THROW(ParametersCalculator::calculateParameters(physicalParameters), std::invalid_argument);
  physicalParameters.nStepsPerTurn = -1;
  BOOST_CHECK_THROW(ParametersCalculator::calculateParameters(physicalParameters), std::invalid_argument);

  physicalParameters = vt21Parameters;
  physicalParameters.timeToVMax = 0;
  BOOST_CHECK_THROW(ParametersCalculator::calculateParameters(physicalParameters), std::invalid_argument);
  physicalParameters.timeToVMax = -1;
  BOOST_CHECK_THROW(ParametersCalculator::calculateParameters(physicalParameters), std::invalid_argument);
}

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Weffc++"
BOOST_AUTO_TEST_CASE(testPluseDivVMaxRanges) {
#pragma GCC diagnostic pop

  ParametersCalculator::PhysicalParameters maxPulseDivParameters(32, // max system clock
      1,                                                             // min microsteps
      200,
      4,   // very low maxRPM
      0.2, // adjusted so other parameters stay in range
      0.24);
  // should lead to pulse div = 16, but the max is 13

  ParametersCalculator::ChipParameters chipParameters =
      ParametersCalculator::calculateParameters(maxPulseDivParameters);
  BOOST_CHECK(chipParameters.pulseDiv == 13);
  BOOST_CHECK(chipParameters.warnings.size() == 1);

  // check that pulseDiv = 13 can be reached without warning
  ParametersCalculator::PhysicalParameters largePulseDivParameters = vt21Parameters;
  largePulseDivParameters.maxRPM = 2;
  largePulseDivParameters.timeToVMax = 1.8;

  chipParameters = ParametersCalculator::calculateParameters(largePulseDivParameters);
  BOOST_CHECK(chipParameters.pulseDiv == 13);
  BOOST_CHECK(chipParameters.warnings.size() == 0);

  // check with settings where the not rounded
  // value of pulseDiv is ]0..-1[, so the special case
  // static_cast<int>(pulseDiv) = 0 and pulseDiv is in a bad range
  // so v_max is out of range is covered
  ParametersCalculator::PhysicalParameters minPulseDivParameters(2, // low system clock
      16, 200,
      2000, // high maxRPM
      0.5, 0.24);
  // should lead to pulse div < 0, but the min is 0
  // This leads to a v_max which is out of range (3495) and has to be
  // limited. => desired v_max cannot be reached
  // Two warnings expected

  chipParameters = ParametersCalculator::calculateParameters(minPulseDivParameters);
  BOOST_CHECK(chipParameters.pulseDiv == 0);
  BOOST_CHECK(chipParameters.vMax == 2047);
  BOOST_CHECK(chipParameters.warnings.size() == 2);

  // check that pulseDiv = 0 can be reached without warning
  // v_max must be smaller than the maximum
  ParametersCalculator::PhysicalParameters smallPulseDivParameters(16, 16, 800, 2000, 0.5, 0.24);

  chipParameters = ParametersCalculator::calculateParameters(smallPulseDivParameters);
  BOOST_CHECK(chipParameters.pulseDiv == 0);
  BOOST_CHECK(chipParameters.vMax == 1747);
  BOOST_CHECK(chipParameters.warnings.size() == 0);

  // If the requested speed is way too slow vMax will be calculated as 0,
  // which will lead to an exception
  ParametersCalculator::PhysicalParameters tooSlowParameters(32, // max system clock
      1,                                                         // min microsteps
      1,                                                         // very low (probably wrong) step per turn
      2,                                                         // very low maxRPM
      0.5, 0.24);

  BOOST_CHECK_THROW(ParametersCalculator::calculateParameters(tooSlowParameters), std::out_of_range);
}

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Weffc++"
BOOST_AUTO_TEST_CASE(testRampDivAMaxRanges) {
#pragma GCC diagnostic pop

  ParametersCalculator::PhysicalParameters maxRampDivParameters = vt21Parameters;
  maxRampDivParameters.timeToVMax = 10; // very slow acceleration

  ParametersCalculator::ChipParameters chipParameters = ParametersCalculator::calculateParameters(maxRampDivParameters);
  BOOST_CHECK(chipParameters.rampDiv == 13);
  BOOST_CHECK(chipParameters.warnings.size() == 1);

  // check that rampDiv = 13 can be reached without warning
  ParametersCalculator::PhysicalParameters largeRampDivParameters = vt21Parameters;
  largeRampDivParameters.timeToVMax = 2; // slow acceleration

  chipParameters = ParametersCalculator::calculateParameters(largeRampDivParameters);
  BOOST_CHECK(chipParameters.rampDiv == 13);
  BOOST_CHECK(chipParameters.warnings.size() == 0);

  // Tuned so the other parameters stay in range.
  // Check with settings where the not rounded
  // value of pulseDiv is ]0..-1[, so the special case
  // 'static_cast<int>(pulseDiv) = 0 and pulseDiv is in a bad range
  // so v_max is out of range' is covered
  ParametersCalculator::PhysicalParameters minRampDivParameters(8, 8, 200, 5000,
      0.0005, // very fast acceleration
      0.24);
  // should lead to rapDiv < 0 , but the min is 0
  // This leads to a a_max which is out of range (2236) and has to be
  // limited. => desired a_max cannot be reached
  // Two warnings expected
  chipParameters = ParametersCalculator::calculateParameters(minRampDivParameters);
  BOOST_CHECK(chipParameters.rampDiv == 0);
  BOOST_CHECK(chipParameters.aMax == 2047);
  BOOST_CHECK(chipParameters.warnings.size() == 2);

  // check that rampDiv = 0 can be reached without warning
  // aMax must not be maximum
  // Tuned so other parameters are in range
  ParametersCalculator::PhysicalParameters smallRampDivParameters(8, 16, 200, 2000,
      0.001, // very fast acceleration
      0.24);
  chipParameters = ParametersCalculator::calculateParameters(smallRampDivParameters);
  BOOST_CHECK(chipParameters.rampDiv == 0);
  BOOST_CHECK(chipParameters.aMax == 1789);
  BOOST_CHECK(chipParameters.warnings.size() == 0);

  ParametersCalculator::PhysicalParameters lowAMaxParameters = vt21Parameters;
  lowAMaxParameters.timeToVMax = 150; // extremely low acceleration
  lowAMaxParameters.maxRPM = 20;      // with 200 also pDiv is out of range
  // AMax is below the recommended value of 20, there whould be
  // an additional warning
  chipParameters = ParametersCalculator::calculateParameters(lowAMaxParameters);
  BOOST_CHECK(chipParameters.rampDiv == 13);
  BOOST_CHECK(chipParameters.aMax == 15);
  BOOST_CHECK(chipParameters.warnings.size() == 2);

  // If the requested acceleration way too slow aMax will be calculated
  // as 0, which will lead to an exception
  ParametersCalculator::PhysicalParameters tooSlowParameters = vt21Parameters;
  tooSlowParameters.timeToVMax = 10000; // way too slow acceleration
  BOOST_CHECK_THROW(ParametersCalculator::calculateParameters(tooSlowParameters), std::out_of_range);
}

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Weffc++"
BOOST_AUTO_TEST_CASE(testPDiv) {
#pragma GCC diagnostic pop

  ParametersCalculator::PhysicalParameters physicalParameters = vt21Parameters;

  // pDiv too small
  physicalParameters.timeToVMax = 0.005;
  BOOST_CHECK_THROW(ParametersCalculator::calculateParameters(physicalParameters), std::out_of_range);

  // pDiv too large
  physicalParameters.timeToVMax = 100;
  BOOST_CHECK_THROW(ParametersCalculator::calculateParameters(physicalParameters), std::out_of_range);

  // check that pDiv = 13 can be reached
  physicalParameters.timeToVMax = 60;
  ParametersCalculator::ChipParameters chipParameters = ParametersCalculator::calculateParameters(physicalParameters);
  BOOST_CHECK(chipParameters.pDiv == 13);

  // check that pDiv = 0 can be reached
  physicalParameters.timeToVMax = 0.01;
  chipParameters = ParametersCalculator::calculateParameters(physicalParameters);
  BOOST_CHECK(chipParameters.pDiv == 0);
}

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Weffc++"
BOOST_AUTO_TEST_CASE(testCalculatePhysicalParametersRoundTrip) {
#pragma GCC diagnostic pop

  // The chip parameters are a quantisation of the physical parameters, so the
  // round trip has to reproduce the chip parameters, not the physical ones.
  std::vector<ParametersCalculator::PhysicalParameters> const parameterSets{vt21Parameters,
      ParametersCalculator::PhysicalParameters(32, 1, 200, 200, 0.5, 0.24),
      ParametersCalculator::PhysicalParameters(16, 64, 400, 300, 0.2, 1.0),
      ParametersCalculator::PhysicalParameters(8, 2, 100, 1000, 1.0, 0.1),
      ParametersCalculator::PhysicalParameters(32, 16, 200, 400, 0.1, 2.0)};

  for(auto const& physicalParameters : parameterSets) {
    ParametersCalculator::ChipParameters const chipParameters =
        ParametersCalculator::calculateParameters(physicalParameters);
    ParametersCalculator::PhysicalParameters const derivedParameters =
        ParametersCalculator::calculatePhysicalParameters(
            chipParameters, physicalParameters.systemClock, physicalParameters.nStepsPerTurn);
    ParametersCalculator::ChipParameters const recalculatedParameters =
        ParametersCalculator::calculateParameters(derivedParameters);

    BOOST_CHECK_EQUAL(derivedParameters.systemClock, physicalParameters.systemClock);
    BOOST_CHECK_EQUAL(derivedParameters.nStepsPerTurn, physicalParameters.nStepsPerTurn);
    BOOST_CHECK_EQUAL(derivedParameters.microsteps, physicalParameters.microsteps);

    BOOST_CHECK_EQUAL(recalculatedParameters.pulseDiv, chipParameters.pulseDiv);
    BOOST_CHECK_EQUAL(recalculatedParameters.rampDiv, chipParameters.rampDiv);
    BOOST_CHECK_EQUAL(recalculatedParameters.vMax, chipParameters.vMax);
    BOOST_CHECK_EQUAL(recalculatedParameters.aMax, chipParameters.aMax);
    BOOST_CHECK_EQUAL(recalculatedParameters.pDiv, chipParameters.pDiv);
    BOOST_CHECK_EQUAL(recalculatedParameters.pMul, chipParameters.pMul);
    BOOST_CHECK_EQUAL(recalculatedParameters.controllerMicroStepValue, chipParameters.controllerMicroStepValue);
    BOOST_CHECK_EQUAL(recalculatedParameters.driverMicroStepValue, chipParameters.driverMicroStepValue);
    BOOST_CHECK_EQUAL(recalculatedParameters.currentScale, chipParameters.currentScale);
  }
}

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Weffc++"
BOOST_AUTO_TEST_CASE(testCalculatePhysicalParametersFromConfigFile) {
#pragma GCC diagnostic pop

  // The chip parameters of a config file for a motor with 16 microsteps,
  // 200 full steps per turn, 400 RPM, 0.1 s to vMax and 1 A maximum current at
  // a system clock of 32 MHz.
  ParametersCalculator::ChipParameters const chipParameters(5, // pulseDiv
      9,                                                       // rampDiv
      0x728,                                                   // aMax
      0x576,                                                   // vMax
      5,                                                       // pDiv
      0x59,                                                    // pMul
      4,                                                       // controllerMicroStepValue
      4,                                                       // driverMicroStepValue
      28,                                                      // currentScale
      std::list<std::string>());                               // an empty list

  ParametersCalculator::PhysicalParameters const physicalParameters =
      ParametersCalculator::calculatePhysicalParameters(chipParameters, 32, 200);

  BOOST_CHECK_EQUAL(physicalParameters.systemClock, 32);
  BOOST_CHECK_EQUAL(physicalParameters.nStepsPerTurn, 200);
  BOOST_CHECK_EQUAL(physicalParameters.microsteps, 16);
  BOOST_CHECK_CLOSE(physicalParameters.maxRPM, 400, 0.1);
  BOOST_CHECK_CLOSE(physicalParameters.timeToVMax, 0.1, 0.1);
  // the smallest current which results in current scale 28
  BOOST_CHECK_CLOSE(physicalParameters.iMax, 29. * 1.1 / 32., 0.1);
}

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Weffc++"
BOOST_AUTO_TEST_CASE(testCalculatePhysicalParametersInvalid) {
#pragma GCC diagnostic pop

  ParametersCalculator::ChipParameters const chipParameters(
      5, 9, 0x728, 0x576, 5, 0x59, 4, 4, 28, std::list<std::string>());

  BOOST_CHECK_THROW(ParametersCalculator::calculatePhysicalParameters(chipParameters, 0.5, 200), std::invalid_argument);
  BOOST_CHECK_THROW(ParametersCalculator::calculatePhysicalParameters(chipParameters, 33, 200), std::invalid_argument);
  BOOST_CHECK_THROW(ParametersCalculator::calculatePhysicalParameters(chipParameters, 32, 0), std::invalid_argument);

  ParametersCalculator::ChipParameters invalidChipParameters = chipParameters;
  invalidChipParameters.vMax = 0;
  BOOST_CHECK_THROW(
      ParametersCalculator::calculatePhysicalParameters(invalidChipParameters, 32, 200), std::invalid_argument);

  invalidChipParameters = chipParameters;
  invalidChipParameters.aMax = 0;
  BOOST_CHECK_THROW(
      ParametersCalculator::calculatePhysicalParameters(invalidChipParameters, 32, 200), std::invalid_argument);

  invalidChipParameters = chipParameters;
  invalidChipParameters.controllerMicroStepValue = 7;
  BOOST_CHECK_THROW(
      ParametersCalculator::calculatePhysicalParameters(invalidChipParameters, 32, 200), std::invalid_argument);
}

BOOST_AUTO_TEST_SUITE_END()
