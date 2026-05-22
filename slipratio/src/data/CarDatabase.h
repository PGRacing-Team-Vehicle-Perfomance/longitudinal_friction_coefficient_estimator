#ifndef CARDATABASE_H
#define CARDATABASE_H

#include <string>
#include <vector>
#include "CarData.h"

class CarDatabase {
private:
    std::string carDataDir;
    std::string inputFilesDir;
    
    std::string getCarFilePath(const std::string& carName) const;
    std::string getCurrentTimestamp() const;

public:
    CarDatabase(const std::string& carDir, const std::string& inputDir);
    
    // Directory management
    void ensureCarDataDirectory();
    
    // Car data operations
    bool loadCar(const std::string& carName, CarData& car);
    bool saveCar(const CarData& car);
    bool deleteCar(const std::string& carName);
    
    // List operations
    std::vector<std::string> listSavedCars();
    std::vector<std::string> listInputFiles();
};

#endif // CARDATABASE_H
