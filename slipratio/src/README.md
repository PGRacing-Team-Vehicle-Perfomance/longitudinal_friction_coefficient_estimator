# Slip Ratio Analysis Tool - Refactored Code Structure

This document describes the refactored code structure of the slipratio project, divided into logical modules for better readability and maintainability.

## Directory Structure

```
slipratio/
├── src/
│   ├── config/           # Configuration and constants
│   │   ├── VehicleConfig.h
│   │   └── VehicleConfig.cpp
│   ├── physics/          # Physics calculations and models
│   │   ├── TirePhysics.h
│   │   ├── TirePhysics.cpp
│   │   ├── RoadLoadModel.h
│   │   └── RoadLoadModel.cpp
│   ├── data/             # Data structures and I/O
│   │   ├── CarData.h
│   │   ├── CarDatabase.h
│   │   ├── CarDatabase.cpp
│   │   ├── CSVParser.h
│   │   ├── CSVParser.cpp
│   │   ├── DataBinner.h
│   │   └── DataBinner.cpp
│   ├── processing/       # Data processing and filtering
│   │   └── (to be added)
│   ├── visualization/    # Plotting and data export
│   │   └── (to be added)
│   └── ui/              # User interface and menus
│       └── (to be added)
├── slipratio.cpp        # Original monolithic file (to be replaced)
└── main.cpp             # New entry point (to be created)
```

## Module Descriptions

### 1. Configuration Module (`config/`)

**VehicleConfig** - Central configuration class containing all vehicle parameters and algorithm settings.

**Key Features:**
- Vehicle physical parameters (mass, wheelbase, CG location)
- Aerodynamic settings (downforce, drag)
- Tire model parameters
- Algorithm thresholds (WOT detection, coastdown filtering)
- Gear change filtering configuration
- Binning settings
- File paths and output names

**Methods:**
- `getEffectiveMass()` - Returns mass including rotational inertia if enabled

### 2. Physics Module (`physics/`)

**TirePhysics** - Tire physics calculations

**Methods:**
- `calcEffectiveRadius(Fz_wheel)` - Calculate tire radius based on vertical load
- `calcDownforceTotal(v_kph)` - Calculate aerodynamic downforce
- `calcDragForce(v_kph)` - Calculate aerodynamic drag force

**RoadLoadModel** - Road load coefficient fitting and prediction

**Methods:**
- `fitFromCoastdownData(speeds, forces, outCoeff)` - Fit A, B, C coefficients from coastdown data
- `predictResistanceForce(speed_kph, coeff)` - Calculate resistance force at given speed
- `solve3x3()` / `solve2x2()` - Matrix solvers for coefficient fitting

### 3. Data Module (`data/`)

**CarData** - Data structure for storing car profile information
- Road load coefficients
- Raw coastdown data points
- Slip ratio samples (both old velocity-based and new loaded-radius methods)

**CarDatabase** - Car profile persistence and management

**Methods:**
- `loadCar(carName, car)` - Load car profile from disk
- `saveCar(car)` - Save car profile to disk
- `deleteCar(carName)` - Delete car profile
- `listSavedCars()` - List all saved car profiles
- `listInputFiles()` - List available input CSV files
- `ensureCarDataDirectory()` - Create car_data directory if needed

**CSVParser** - CSV parsing utilities

**Static Methods:**
- `parseLine(line)` - Parse CSV line into fields
- `formatField(field)` - Format field for CSV output with proper quoting
- `stripBOM(s)` - Remove UTF-8 BOM from string
- `toDouble(s, v)` - Convert string to double
- `findColByKey(header, keys)` - Find column by matching keywords
- `findAllColsByKey(header, keys)` - Find all columns matching keywords

**DataBinner** - Statistical binning operations

**Static Methods:**
- `computeBinnedStats(values, data, min, max, binWidth)` - Compute mean and std dev for binned data

## Design Principles

### Separation of Concerns
Each module has a single, well-defined responsibility:
- **Config**: Holds all configuration parameters
- **Physics**: Implements physics calculations
- **Data**: Handles data structures and persistence
- **Processing**: Processes telemetry data
- **Visualization**: Generates plots and exports
- **UI**: User interaction and menu navigation

### Dependency Management
Modules depend on each other in a clear hierarchy:
```
UI → Processing → Physics → Config
  ↘    ↓        ↘    ↓
   Data ←--------- Config
```

### Testability
Each class can be tested independently:
- Physics calculations can be unit tested
- Data I/O can be tested with mock files
- Processing logic can be tested with sample data

### Maintainability
- Clear class boundaries make it easy to understand each component
- Configuration is centralized in VehicleConfig
- Physics models can be swapped or updated independently
- Data formats are encapsulated in CarData and CarDatabase

## Usage Example

```cpp
#include "config/VehicleConfig.h"
#include "physics/TirePhysics.h"
#include "physics/RoadLoadModel.h"
#include "data/CarDatabase.h"

int main() {
    // Load configuration
    VehicleConfig config;
    
    // Initialize physics
    TirePhysics tirePhysics(config);
    RoadLoadModel roadLoadModel(config, tirePhysics);
    
    // Initialize database
    CarDatabase carDb(config.carDataDir, config.inputFilesDir);
    carDb.ensureCarDataDirectory();
    
    // Load car data
    CarData car;
    if (carDb.loadCar("MyRaceCar", car)) {
        // Process data...
    }
    
    return 0;
}
```

## Migration Notes

The refactored code maintains backward compatibility with existing car data files and output formats. The original `slipratio.cpp` file remains unchanged until the full refactoring is complete and tested.

### Breaking Changes
None - this is a pure refactoring with no functional changes.

### Benefits of Refactored Code
1. **Better Organization** - Related functionality grouped together
2. **Easier to Understand** - Clear module boundaries and responsibilities
3. **More Maintainable** - Changes are localized to specific modules
4. **More Testable** - Individual components can be tested independently
5. **Reusable** - Physics and data processing classes can be used in other projects
6. **Documented** - Each class has a clear purpose and interface

## Next Steps

1. Complete remaining modules (processing, visualization, ui)
2. Create new main.cpp using refactored classes
3. Add CMakeLists.txt for build configuration
4. Test compilation and functionality
5. Update main README.md with new structure information
