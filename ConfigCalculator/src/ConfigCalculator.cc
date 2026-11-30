#include "ConfigCalculator.h"

#include "TMC260Words.h"
#include "TMC429Words.h"

#include <stdexcept>

using namespace mtca4u;

MotorControlerConfig ConfigCalculator::calculateConfig(
    ParametersCalculator::ChipParameters const& chipParameters, EndSwitchConfig const& endSwitchConfig) {
  // the return value
  MotorControlerConfig motorControlerConfig;

  motorControlerConfig.driverControlData.setMicroStepResolution(chipParameters.driverMicroStepValue);

  motorControlerConfig.stallGuardControlData.setCurrentScale(chipParameters.currentScale);

  // This is cheating a bit. We know that the endSwitchConfig
  // already contains the right bit sequence for RampMode 0, which
  // we want.
  // At least we do a check that the values are ok (an enum
  // can hold any value if you static_cast an in to it)
  checkEndSwitchConfig(endSwitchConfig);
  motorControlerConfig.referenceConfigAndRampModeData.setDATA(endSwitchConfig);

  motorControlerConfig.proportionalityFactorData.setDivisionParameter(chipParameters.pDiv);
  // special treatment for pmul. The config only wants the lower 7 bits
  // Blank out the highest bit (bit 7), but leave the invalid bits
  // 16..31 for a range check
  motorControlerConfig.proportionalityFactorData.setMultiplicationParameter(chipParameters.pMul & 0xFFFFFF7F);

  // the name is a bit length. get a variable for better readability
  DividersAndMicroStepResolutionData& dividersAndMicroStepResolutionData =
      motorControlerConfig.dividersAndMicroStepResolutionData;
  dividersAndMicroStepResolutionData.setMicroStepResolution(chipParameters.controllerMicroStepValue);
  dividersAndMicroStepResolutionData.setRampDivider(chipParameters.rampDiv);
  dividersAndMicroStepResolutionData.setPulseDivider(chipParameters.pulseDiv);

  motorControlerConfig.maximumVelocity = chipParameters.vMax;
  motorControlerConfig.maximumAcceleration = chipParameters.aMax;

  return motorControlerConfig;
}

ParametersCalculator::ChipParameters ConfigCalculator::getChipParameters(mtca4u::MotorControlerConfig const& config) {
  return {config.dividersAndMicroStepResolutionData.getPulseDivider(),
      config.dividersAndMicroStepResolutionData.getRampDivider(), config.maximumAcceleration, config.maximumVelocity,
      config.proportionalityFactorData.getDivisionParameter(),
      config.proportionalityFactorData.getMultiplicationParameter(),
      config.dividersAndMicroStepResolutionData.getMicroStepResolution(),
      config.driverControlData.getMicroStepResolution(), config.stallGuardControlData.getCurrentScale(),
      std::list<std::string>()};
}

ConfigCalculator::EndSwitchConfig ConfigCalculator::getEndSwitchConfig(mtca4u::MotorControlerConfig const& config) {
  unsigned int endSwitchConfig = USE_BOTH;
  if(config.referenceConfigAndRampModeData.getDISABLE_STOP_L()) {
    endSwitchConfig |= IGNORE_NEGATIVE;
  }
  if(config.referenceConfigAndRampModeData.getDISABLE_STOP_R()) {
    endSwitchConfig |= IGNORE_POSITIVE;
  }
  return static_cast<EndSwitchConfig>(endSwitchConfig);
}

void ConfigCalculator::checkEndSwitchConfig(EndSwitchConfig const& endSwitchConfig) {
  switch(endSwitchConfig) {
    case USE_BOTH:
    case IGNORE_NEGATIVE:
    case IGNORE_POSITIVE:
    case IGNORE_BOTH:
      return;
    default:
      std::stringstream errorMessage;
      errorMessage << endSwitchConfig << " is not a valid EndSwitchConfig!";
      throw std::invalid_argument(errorMessage.str());
  }
}
