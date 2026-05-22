#pragma once
#include <vector>
#include <string>
#include "constants.cpp"
#include "car.h"
#include <filesystem>
#include <iostream>
#include "file_analysis.h"

class ui
{
	std::vector<std::string> savedCars;
	std::vector<std::string> getSavedCars();
	vector<string> fileList;
	vector<string> getFileList();

	bool deleteCarData(const std::string& carName);
	void deleteCar();

	string getInputFile();

	void carMenuAnalysis(car* Car);
	void carMenu(car* Car);
public:
	std::string getCarFilePath(const std::string& carName);
	void mainMenu();
};

