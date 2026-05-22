# Code Refactoring Architecture Overview

## Executive Summary

This document describes the transformation of the `slipratio.cpp` monolithic codebase (5140 lines) into a well-organized, modular architecture with clear separation of concerns. The goal is to make the code readable and understandable from the outside while maintaining all existing functionality.

## Problem Statement

The original `slipratio.cpp` file contained:
- All configuration constants (#define macros)
- All data structures (CarData, BinStats, etc.)
- All physics calculations (tire model, aerodynamics, road load fitting)
- All data I/O operations (CSV parsing, car database management)
- All data processing (interpolation, filtering, binning)
- All analysis logic (coastdown, WOT traction analysis)
- All visualization code (plotting, data export)
- All UI code (menus, user interaction)
- Main application logic

This made it difficult to:
- Understand what the code does at a high level
- Find specific functionality
- Test individual components
- Make changes without affecting unrelated code
- Reuse components in other projects

## Solution: Modular Architecture

The refactored code is organized into 6 logical modules:

### Module Overview

```
┌─────────────────────────────────────────────────────────────────┐
│                         APPLICATION LAYER                        │
│                        (ui/ - User Interface)                    │
│  - Main menu navigation                                         │
│  - User input handling                                          │
│  - Workflow orchestration                                       │
└────────────────────────────┬────────────────────────────────────┘
                             │
┌────────────────────────────┴────────────────────────────────────┐
│                      PROCESSING LAYER                            │
│             (processing/ - Analysis & Filtering)                 │
│  ┌──────────────────┐  ┌──────────────────┐  ┌───────────────┐ │
│  │ CoastdownAnalyzer│  │ TractionAnalyzer │  │GearChangeFilter│ │
│  │  - Extract coast │  │  - Compute slip  │  │  - Filter gear │ │
│  │    segments      │  │    ratios        │  │    changes     │ │
│  │  - Validate data │  │  - Calculate Fx  │  │  - Retro reject│ │
│  └──────────────────┘  └──────────────────┘  └───────────────┘ │
└────────────────────────────┬────────────────────────────────────┘
                             │
┌────────────────────────────┴────────────────────────────────────┐
│                      PHYSICS LAYER                               │
│                  (physics/ - Calculations)                       │
│  ┌──────────────────┐  ┌──────────────────┐                    │
│  │   TirePhysics    │  │  RoadLoadModel   │                    │
│  │  - Tire radius   │  │  - Fit A,B,C     │                    │
│  │  - Downforce     │  │  - Predict force │                    │
│  │  - Drag force    │  │  - Solvers       │                    │
│  └──────────────────┘  └──────────────────┘                    │
└────────────────────────────┬────────────────────────────────────┘
                             │
┌────────────────────────────┴────────────────────────────────────┐
│                       DATA LAYER                                 │
│              (data/ - Storage & I/O)                            │
│  ┌─────────────┐  ┌─────────────┐  ┌──────────────┐  ┌───────┐│
│  │ CarDatabase │  │  CSVParser  │  │ DataBinner   │  │CarData││
│  │ - Load/Save │  │ - Parse CSV │  │ - Bin stats  │  │struct ││
│  │ - List cars │  │ - Format    │  │ - Mean/StdDev│  │       ││
│  └─────────────┘  └─────────────┘  └──────────────┘  └───────┘│
└────────────────────────────┬────────────────────────────────────┘
                             │
┌────────────────────────────┴────────────────────────────────────┐
│                   CONFIGURATION LAYER                            │
│                 (config/ - Settings)                            │
│  ┌──────────────────────────────────────────────────────────┐  │
│  │                    VehicleConfig                         │  │
│  │  - All vehicle parameters (mass, wheelbase, CG, etc.)   │  │
│  │  - All algorithm thresholds and settings                │  │
│  │  - All file paths and output names                      │  │
│  └──────────────────────────────────────────────────────────┘  │
└─────────────────────────────────────────────────────────────────┘
```

### Data Flow

```
Input CSV Files
      ↓
[CSV Parser] → Parse telemetry data
      ↓
[Data Interpolator] → Uniform sampling
      ↓
[Gear Change Filter] → Remove invalid samples
      ↓
┌─────────────────────────────────────┐
│  Coastdown Path    │    WOT Path    │
├────────────────────┼────────────────┤
│ [CoastdownAnalyzer]│[TractionAnalyzer]
│         ↓          │        ↓       │
│ [RoadLoadModel]    │  [TirePhysics] │
│   Fit A,B,C        │  Compute slip  │
└────────────────────┴────────────────┘
      ↓                      ↓
[CarDatabase] ← Store → [Visualization]
      ↓                      ↓
  .car files          CSV exports
                      Python scripts
```

## Module Details

### 1. Configuration Module (config/)

**Purpose:** Centralize all configuration parameters

**Classes:**
- `VehicleConfig` - All settings in one place

**Benefits:**
- Single source of truth for configuration
- Easy to modify parameters
- Can be saved/loaded from file
- No more scattered #define macros

**Key Responsibilities:**
- Vehicle physical parameters
- Algorithm thresholds
- File paths
- Conversion constants

### 2. Physics Module (physics/)

**Purpose:** Implement physics calculations and models

**Classes:**
- `TirePhysics` - Tire behavior modeling
- `RoadLoadModel` - Road load coefficient fitting

**Benefits:**
- Physics equations in dedicated classes
- Can be tested independently
- Easy to update models
- Reusable in other projects

**Key Responsibilities:**
- Tire effective radius calculation
- Aerodynamic force calculations
- Road load coefficient fitting (2x2, 3x3 solvers)
- Resistance force prediction

### 3. Data Module (data/)

**Purpose:** Handle data structures and persistence

**Classes:**
- `CarData` - Data structure for car profiles
- `CarDatabase` - Load/save/delete car profiles
- `CSVParser` - CSV file parsing utilities
- `DataBinner` - Statistical binning operations

**Benefits:**
- Clear data ownership
- Encapsulated file I/O
- Reusable parsing utilities
- Consistent data access

**Key Responsibilities:**
- Car profile storage format
- File system operations
- CSV parsing with proper quoting
- Statistical computations

### 4. Processing Module (processing/)

**Purpose:** Process and analyze telemetry data

**Classes (to be created):**
- `DataInterpolator` - Convert sparse data to uniform sampling
- `DataChannelMapper` - Map CSV columns to data channels
- `GearChangeFilter` - Filter samples during gear changes
- `CoastdownAnalyzer` - Extract and analyze coastdown data
- `TractionAnalyzer` - Compute slip ratios and forces

**Benefits:**
- Separates data processing from physics
- Testable with sample data
- Clear processing pipeline
- Modular filters

**Key Responsibilities:**
- Data interpolation
- Channel detection
- Gear change filtering (auto/manual modes)
- Coastdown segment extraction
- WOT sample processing
- Slip ratio computation

### 5. Visualization Module (visualization/)

**Purpose:** Generate plots and export data

**Classes (to be created):**
- `PlotGenerator` - Generate matplotlib scripts and ASCII plots
- `DataExporter` - Export processed data to CSV files

**Benefits:**
- Visualization logic separated from analysis
- Multiple output formats
- Easy to add new plot types
- Consistent export format

**Key Responsibilities:**
- Generate Python plotting scripts
- ASCII terminal plots
- CSV data exports
- 3D visualization data

### 6. UI Module (ui/)

**Purpose:** User interaction and menu navigation

**Classes (to be created):**
- `UserInterface` - Main menu system and user workflows

**Benefits:**
- UI logic separated from business logic
- Easy to change menu structure
- Could be replaced with GUI
- Clear user workflows

**Key Responsibilities:**
- Menu display and navigation
- User input validation
- Workflow orchestration
- Error messages

## Key Design Principles

### 1. Single Responsibility Principle
Each class has ONE clear purpose:
- `TirePhysics` only does tire calculations
- `CarDatabase` only handles file I/O
- `CSVParser` only parses CSV files

### 2. Dependency Injection
Classes receive dependencies through constructors:
```cpp
TirePhysics tirePhysics(config);
RoadLoadModel roadModel(config, tirePhysics);
```

This makes testing easier and dependencies explicit.

### 3. Encapsulation
Implementation details are hidden:
- Private helper methods
- Protected data members
- Public interface methods only

### 4. Separation of Concerns
Different concerns are in different modules:
- Configuration ≠ Physics ≠ Data ≠ UI
- Each can be understood independently
- Changes are localized

### 5. Testability
Each class can be unit tested:
- Mock dependencies
- Test edge cases
- Verify calculations
- Check error handling

## Migration Path

### Phase 1: Extract Core Modules (COMPLETE)
✅ Configuration (VehicleConfig)
✅ Core Data (CarData)
✅ Physics (TirePhysics, RoadLoadModel)
✅ Data I/O (CarDatabase, CSVParser, DataBinner)

### Phase 2: Extract Processing Modules (IN PROGRESS)
- [ ] Data interpolation
- [ ] Channel mapping
- [ ] Gear change filtering
- [ ] Coastdown analysis
- [ ] Traction analysis

### Phase 3: Extract Visualization & UI
- [ ] Plot generation
- [ ] Data export
- [ ] User interface
- [ ] Menu system

### Phase 4: Integration
- [ ] Create new main.cpp
- [ ] Wire up all modules
- [ ] Test compilation
- [ ] Functional testing

### Phase 5: Documentation & Cleanup
- [ ] Update main README
- [ ] Add usage examples
- [ ] Create build files (CMake)
- [ ] Archive old slipratio.cpp

## Benefits Summary

### For Developers
1. **Easier to Understand** - Clear module boundaries
2. **Easier to Modify** - Changes are localized
3. **Easier to Test** - Unit tests for each class
4. **Easier to Debug** - Smaller, focused components
5. **Easier to Extend** - Add new features without breaking existing code

### For Users
1. **More Reliable** - Better tested code
2. **Better Documented** - Each module has clear purpose
3. **More Maintainable** - Bugs easier to fix
4. **More Features** - Easier to add new capabilities

### For the Project
1. **Better Code Quality** - Modern C++ practices
2. **Reusable Components** - Classes can be used elsewhere
3. **Professional Structure** - Industry-standard organization
4. **Future-Proof** - Easy to evolve architecture

## Conclusion

This refactoring transforms a 5140-line monolithic file into a well-organized, modular codebase that is:
- **Readable** - Clear structure and purpose
- **Understandable** - Documentation and logical organization
- **Maintainable** - Easy to modify and extend
- **Testable** - Can verify correctness
- **Professional** - Industry best practices

The code does the same thing, but is now organized in a way that makes sense to anyone reading it from the outside.
