#ifndef BIPEDALV1_BATTERYMANAGER_H
#define BIPEDALV1_BATTERYMANAGER_H

#include "drivers/ADC.h"

namespace Biped {

    class BatteryManager {
    private:
        // Battery calibration
        static constexpr float min_battery_voltage = 10.6f;
        static constexpr float max_battery_voltage = 12.6f;

        // Voltage divider resistances (kOhm)
        static constexpr float Resistor1 = 98.0f;
        static constexpr float Resistor2 = 31.8f;

        static constexpr float ADC_REFERENCE_VOLTAGE = 3.3f;
        static constexpr float ADC_MAX_VALUE = 4095.0f;

        F411::ADC::ADC<F411::Pins::A4> adc{};

    public:
        void initialize() {
            adc.enable(
                F411::ADC::Resolution::VeryHigh,
                F411::ADC::SampleTime::Cycles480
            );

            adc.enableDMARead();
        }

        [[nodiscard]] float getADCValue() const {
            return static_cast<float>(adc.buffer[0]);
        }

        [[nodiscard]] float getBatteryVoltage() const {
            const float pin_voltage =
                getADCValue() / ADC_MAX_VALUE * ADC_REFERENCE_VOLTAGE;

            return pin_voltage *
                   (Resistor1 + Resistor2) / Resistor2;
        }

        [[nodiscard]] float getBatteryPercentage() const {
            const float percentage =
                ((getBatteryVoltage() - min_battery_voltage) /
                 (max_battery_voltage - min_battery_voltage)) * 100.0f;

            if (percentage > 100.0f) {
                return 100.0f;
            }

            if (percentage < 0.0f) {
                return 0.0f;
            }

            return percentage;
        }
    };

}

#endif // BIPEDALV1_BATTERYMANAGER_H