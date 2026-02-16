#include "CarDatabase.h"
#include "CSVParser.h"
#include <fstream>
#include <filesystem>
#include <algorithm>
#include <ctime>
#include <iomanip>

namespace fs = std::filesystem;

CarDatabase::CarDatabase(const std::string& carDir, const std::string& inputDir)
    : carDataDir(carDir), inputFilesDir(inputDir) {}

std::string CarDatabase::getCarFilePath(const std::string& carName) const {
    return carDataDir + "/" + carName + ".car";
}

std::string CarDatabase::getCurrentTimestamp() const {
    time_t now = time(0);
    char buf[80];
    struct tm timeinfo;
#ifdef _WIN32
    localtime_s(&timeinfo, &now);
#else
    localtime_r(&now, &timeinfo);
#endif
    strftime(buf, sizeof(buf), "%Y-%m-%d %H:%M:%S", &timeinfo);
    return std::string(buf);
}

void CarDatabase::ensureCarDataDirectory() {
    try {
        fs::create_directory(carDataDir);
    }
    catch (...) {
    }
}

std::vector<std::string> CarDatabase::listSavedCars() {
    std::vector<std::string> cars;

    try {
        if (!fs::exists(carDataDir) || !fs::is_directory(carDataDir)) {
            return cars;
        }

        for (const auto& entry : fs::directory_iterator(carDataDir)) {
            if (entry.is_regular_file() && entry.path().extension() == ".car") {
                cars.push_back(entry.path().stem().string());
            }
        }
    }
    catch (...) {
    }

    return cars;
}

std::vector<std::string> CarDatabase::listInputFiles() {
    std::vector<std::string> files;

    try {
        if (!fs::exists(inputFilesDir) || !fs::is_directory(inputFilesDir)) {
            fs::create_directory(inputFilesDir);
            return files;
        }

        for (const auto& entry : fs::directory_iterator(inputFilesDir)) {
            if (entry.is_regular_file() && entry.path().extension() == ".csv") {
                files.push_back(entry.path().filename().string());
            }
        }

        std::sort(files.begin(), files.end());
    }
    catch (...) {
    }

    return files;
}

bool CarDatabase::loadCar(const std::string& carName, CarData& car) {
    std::ifstream file(getCarFilePath(carName));
    if (!file.is_open()) return false;

    car.name = carName;
    std::string line;

    // Read road load coefficients
    if (std::getline(file, line) && line == "[RoadLoad]") {
        std::getline(file, line);
        car.roadLoad.A = std::stod(line.substr(2));
        std::getline(file, line);
        car.roadLoad.B = std::stod(line.substr(2));
        std::getline(file, line);
        car.roadLoad.C = std::stod(line.substr(2));
        std::getline(file, line);
        car.roadLoad.numPoints = std::stoi(line.substr(10));
        std::getline(file, line);
        car.roadLoad.timestamp = line.substr(10);
    }

    // Read RAW coastdown points
    if (std::getline(file, line) && line == "[CoastdownRawData]") {
        while (std::getline(file, line) && !line.empty() && line[0] != '[') {
            auto parts = CSVParser::parseLine(line);
            if (parts.size() >= 2) {
                car.coastdownSpeeds.push_back(std::stod(parts[0]));
                car.coastdownForces.push_back(std::stod(parts[1]));
            }
        }
    }
    else {
        if (!line.empty() && line[0] != '[') {
            std::getline(file, line);
        }
    }

    // Read RAW slip relative data (OLD method: slip, Fx, speed, Fz)
    if (line == "[SlipRelativeRawData]" || (std::getline(file, line) && line == "[SlipRelativeRawData]")) {
        while (std::getline(file, line) && !line.empty() && line[0] != '[') {
            auto parts = CSVParser::parseLine(line);
            if (parts.size() >= 3) {
                car.slipRelSamples_slip.push_back(std::stod(parts[0]));
                car.slipRelSamples_Fx.push_back(std::stod(parts[1]));
                car.slipRelSamples_speed.push_back(std::stod(parts[2]));
                // Fz is optional for backward compatibility
                if (parts.size() >= 4) {
                    car.slipRelSamples_Fz.push_back(std::stod(parts[3]));
                } else {
                    car.slipRelSamples_Fz.push_back(0.0);  // unknown Fz
                }
            }
        }
    }
    else {
        if (!line.empty() && line[0] != '[') {
            std::getline(file, line);
        }
    }

    // Read RAW slip loaded radius data (NEW method: slip, Fx, speed, Fz)
    if (line == "[SlipLoadedRadiusRawData]" || (std::getline(file, line) && line == "[SlipLoadedRadiusRawData]")) {
        while (std::getline(file, line) && !line.empty()) {
            auto parts = CSVParser::parseLine(line);
            if (parts.size() >= 4) {
                car.slipRLSamples_slip.push_back(std::stod(parts[0]));
                car.slipRLSamples_Fx.push_back(std::stod(parts[1]));
                car.slipRLSamples_speed.push_back(std::stod(parts[2]));
                car.slipRLSamples_Fz.push_back(std::stod(parts[3]));
                // ax is optional for backward compatibility
                if (parts.size() >= 5) {
                    car.slipRLSamples_ax.push_back(std::stod(parts[4]));
                } else {
                    car.slipRLSamples_ax.push_back(0.0);  // unknown ax
                }
            }
        }
    }

    file.close();
    return true;
}

bool CarDatabase::saveCar(const CarData& car) {
    std::ofstream file(getCarFilePath(car.name));
    if (!file.is_open()) return false;

    file << "[RoadLoad]\n";
    file << "A=" << std::fixed << std::setprecision(6) << car.roadLoad.A << "\n";
    file << "B=" << car.roadLoad.B << "\n";
    file << "C=" << car.roadLoad.C << "\n";
    file << "NumPoints=" << car.roadLoad.numPoints << "\n";
    file << "Timestamp=" << car.roadLoad.timestamp << "\n";

    // Save RAW coastdown data points
    file << "[CoastdownRawData]\n";
    for (size_t i = 0; i < car.coastdownSpeeds.size(); i++) {
        file << car.coastdownSpeeds[i] << "," << car.coastdownForces[i] << "\n";
    }

    // Save RAW slip relative data (OLD method: slip, Fx, speed, Fz)
    file << "[SlipRelativeRawData]\n";
    for (size_t i = 0; i < car.slipRelSamples_slip.size(); i++) {
        file << car.slipRelSamples_slip[i] << ","
            << car.slipRelSamples_Fx[i] << ","
            << car.slipRelSamples_speed[i] << ","
            << car.slipRelSamples_Fz[i] << "\n";
    }

    // Save RAW slip loaded radius data (NEW method: slip, Fx, speed, Fz, ax)
    file << "[SlipLoadedRadiusRawData]\n";
    for (size_t i = 0; i < car.slipRLSamples_slip.size(); i++) {
        file << car.slipRLSamples_slip[i] << ","
            << car.slipRLSamples_Fx[i] << ","
            << car.slipRLSamples_speed[i] << ","
            << car.slipRLSamples_Fz[i];
        // Only write ax if available
        if (i < car.slipRLSamples_ax.size()) {
            file << "," << car.slipRLSamples_ax[i];
        }
        file << "\n";
    }

    file.close();
    return true;
}

bool CarDatabase::deleteCar(const std::string& carName) {
    return std::remove(getCarFilePath(carName).c_str()) == 0;
}
