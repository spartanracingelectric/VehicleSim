from Vehicle.BMS.BMSConfig import BMSConfig

def bms_SR17(**overrides):
    """A new BMS with SR18's thresholds. Keyword arguments replace parameters below."""
    parameters = dict(
        max_cell_voltage_threshold_mV=4200.0,
        min_cell_voltage_threshold_mV=2800.0,
        max_temp_threshold_C=60.0,
        min_temp_threshold_C=0.0,
        max_power_threshold_kW=80.0,
        sample_period_s=0.05,    # the bms reads the pack every 50 ms
    )
    parameters.update(overrides)
    return BMSConfig(**parameters)

# demo with made-up readings, only runs when this file is run directly:
# python -m Vehicle.BMS.Configs.bms1
if __name__ == "__main__":
    bms = bms_SR17()
    bms.update_voltages([3950.0, 4000.0, 4210.0, 3900.0])
    bms.update_temperatures([30.0, 35.0, 61.0, 32.0])
    bms.update_current(100000.0)

    print("Voltage metrics:")
    print("Maximum cell voltage:", bms.max_voltage_mV, "mV")
    print("Minimum cell voltage:", bms.min_voltage_mV, "mV")
    print("Average cell voltage:", bms.average_voltage_mV, "mV")
    print("Total pack voltage:", bms.total_voltage_mV, "mV")

    print("\nTemperature metrics:")
    print("Maximum temperature:", bms.max_temperature_C, "C")
    print("Minimum temperature:", bms.min_temperature_C, "C")
    print("Average temperature:", bms.average_temperature_C, "C")

    print("\nPower metrics:")
    print("Current:", bms.current_mA, "mA")
    print("Power:", bms.power_kW, "kW")

    print("\nFaults:")
    print("Overvoltage:", bms.has_overvoltage_fault())
    print("Undervoltage:", bms.has_undervoltage_fault())
    print("Overtemperature:", bms.has_overtemperature_fault())
    print("Undertemperature:", bms.has_undertemperature_fault())
    print("Overpower:", bms.has_overpower_fault())
