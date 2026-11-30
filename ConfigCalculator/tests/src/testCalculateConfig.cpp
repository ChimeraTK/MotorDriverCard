#define BOOST_TEST_MODULE testCalculateConfig
// Only after defining the name include the unit test header.
#include <boost/test/included/unit_test.hpp>
using namespace boost::unit_test_framework;

#include "ConfigCalculator.h"

#include <stdexcept>

BOOST_AUTO_TEST_SUITE(CalculateConfigTestSuite)

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Weffc++"
BOOST_AUTO_TEST_CASE(testCalculateConfig) {
#pragma GCC diagnostic pop

  // Very simple test: check that all values end up in the right
  // bit patterns.
  // Just use numbers counting up from 1
  ParametersCalculator::ChipParameters chipParameters(1, // pulseDiv
      2,                                                 // rampDiv
      3,                                                 // aMax
      4,                                                 // vMax
      5,                                                 // pDiv
      0x86,                                              // pMul has to be between 128 and 255
      7,                                                 // controllerMicroStepValue
      8,                                                 // driverMicroStepValue
      9,                                                 // currentScale
      std::list<std::string>());                         // an empty list

  mtca4u::MotorControlerConfig controllerConfig =
      ConfigCalculator::calculateConfig(chipParameters, ConfigCalculator::IGNORE_BOTH);

  BOOST_CHECK(controllerConfig.driverControlData.getPayloadData() == 8);
  BOOST_CHECK(controllerConfig.stallGuardControlData.getPayloadData() == 0x10009);
  BOOST_CHECK(controllerConfig.referenceConfigAndRampModeData.getDATA() == ConfigCalculator::IGNORE_BOTH);
  // proportionalityFactorData is 0xXX0Y with XX = pmul and y= pdiv
  BOOST_CHECK(controllerConfig.proportionalityFactorData.getDATA() == 0x8605);
  std::cout << std::hex << ".proportionalityFactorData 0x" << controllerConfig.proportionalityFactorData.getDATA()
            << std::dec << std::endl;
  // dividersAndMicroStepResolutionData is 0xXY0Z with
  // X=PulseDiv, Y=RampDiv, Z=controllerMicroStepValue
  BOOST_CHECK(controllerConfig.dividersAndMicroStepResolutionData.getDATA() == 0x1207);
  BOOST_CHECK(controllerConfig.maximumVelocity == 4);
  BOOST_CHECK(controllerConfig.maximumAcceleration == 3);
}

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Weffc++"
BOOST_AUTO_TEST_CASE(testeEndSwitchConfig) {
#pragma GCC diagnostic pop

  // Test that an exception is thrown if you write something invalid to
  // the end switch config enum via static_cast
  // Just use the same parameters as above
  ParametersCalculator::ChipParameters chipParameters(1, // pulseDiv
      2,                                                 // rampDiv
      3,                                                 // aMax
      4,                                                 // vMax
      5,                                                 // pDiv
      0x86,                                              // pMul has to be between 128 and 255
      7,                                                 // controllerMicroStepValue
      8,                                                 // driverMicroStepValue
      9,                                                 // currentScale
      std::list<std::string>());                         // an empty list

  BOOST_CHECK_NO_THROW(ConfigCalculator::calculateConfig(chipParameters, ConfigCalculator::IGNORE_BOTH));
  BOOST_CHECK_NO_THROW(ConfigCalculator::calculateConfig(chipParameters, ConfigCalculator::IGNORE_POSITIVE));
  BOOST_CHECK_NO_THROW(ConfigCalculator::calculateConfig(chipParameters, ConfigCalculator::IGNORE_NEGATIVE));
  BOOST_CHECK_NO_THROW(ConfigCalculator::calculateConfig(chipParameters, ConfigCalculator::IGNORE_BOTH));
  BOOST_CHECK_NO_THROW(ConfigCalculator::calculateConfig(chipParameters, ConfigCalculator::USE_BOTH));

  BOOST_CHECK_THROW(
      ConfigCalculator::calculateConfig(chipParameters, static_cast<ConfigCalculator::EndSwitchConfig>(5)),
      std::invalid_argument);
}

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Weffc++"
BOOST_AUTO_TEST_CASE(testGetChipParameters) {
#pragma GCC diagnostic pop

  ParametersCalculator::ChipParameters const chipParameters(1, // pulseDiv
      2,                                                       // rampDiv
      3,                                                       // aMax
      4,                                                       // vMax
      5,                                                       // pDiv
      0x56,                                                    // pMul, must fit into 7 bits
      6,                                                       // controllerMicroStepValue
      7,                                                       // driverMicroStepValue
      8,                                                       // currentScale
      std::list<std::string>());                               // an empty list

  mtca4u::MotorControlerConfig const controllerConfig =
      ConfigCalculator::calculateConfig(chipParameters, ConfigCalculator::USE_BOTH);

  ParametersCalculator::ChipParameters const extractedParameters =
      ConfigCalculator::getChipParameters(controllerConfig);

  BOOST_CHECK_EQUAL(extractedParameters.pulseDiv, chipParameters.pulseDiv);
  BOOST_CHECK_EQUAL(extractedParameters.rampDiv, chipParameters.rampDiv);
  BOOST_CHECK_EQUAL(extractedParameters.aMax, chipParameters.aMax);
  BOOST_CHECK_EQUAL(extractedParameters.vMax, chipParameters.vMax);
  BOOST_CHECK_EQUAL(extractedParameters.pDiv, chipParameters.pDiv);
  BOOST_CHECK_EQUAL(extractedParameters.pMul, chipParameters.pMul);
  BOOST_CHECK_EQUAL(extractedParameters.controllerMicroStepValue, chipParameters.controllerMicroStepValue);
  BOOST_CHECK_EQUAL(extractedParameters.driverMicroStepValue, chipParameters.driverMicroStepValue);
  BOOST_CHECK_EQUAL(extractedParameters.currentScale, chipParameters.currentScale);
}

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Weffc++"
BOOST_AUTO_TEST_CASE(testGetEndSwitchConfig) {
#pragma GCC diagnostic pop

  ParametersCalculator::ChipParameters const chipParameters(1, 2, 3, 4, 5, 0x56, 6, 7, 8, std::list<std::string>());

  for(auto const endSwitchConfig : {ConfigCalculator::USE_BOTH, ConfigCalculator::IGNORE_NEGATIVE,
          ConfigCalculator::IGNORE_POSITIVE, ConfigCalculator::IGNORE_BOTH}) {
    mtca4u::MotorControlerConfig const controllerConfig =
        ConfigCalculator::calculateConfig(chipParameters, endSwitchConfig);
    BOOST_CHECK(ConfigCalculator::getEndSwitchConfig(controllerConfig) == endSwitchConfig);
  }

  // only the two bits of the end switch configuration may be interpreted, the
  // ramp mode and the other bits of the register are ignored
  mtca4u::MotorControlerConfig controllerConfig =
      ConfigCalculator::calculateConfig(chipParameters, ConfigCalculator::IGNORE_NEGATIVE);
  controllerConfig.referenceConfigAndRampModeData.setRampMode(0x3);
  controllerConfig.referenceConfigAndRampModeData.setSOFT_STOP(1);
  controllerConfig.referenceConfigAndRampModeData.setREF_RnL(1);
  BOOST_CHECK(ConfigCalculator::getEndSwitchConfig(controllerConfig) == ConfigCalculator::IGNORE_NEGATIVE);
}

BOOST_AUTO_TEST_SUITE_END()
