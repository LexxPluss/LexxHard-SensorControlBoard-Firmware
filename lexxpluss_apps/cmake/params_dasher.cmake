# Tuning values for the Dasher machine, kept apart from the feature flags. features_dasher.cmake and
# features_dasher_base.cmake both include this file; each value is guarded, so a value already set
# on the command line or by an earlier file is kept.

# Under charge current the PLC link loses heartbeats in runs; 5 s cut a 26 min bench charge short.
if(NOT DEFINED AUTO_CHARGE_DOCKED_TIMEOUT_MS)
    set(AUTO_CHARGE_DOCKED_TIMEOUT_MS 10000)
endif()
