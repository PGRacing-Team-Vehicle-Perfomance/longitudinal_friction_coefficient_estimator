#pragma once
#include <string>
#include <fstream>

class Samples
{
public:
	virtual ~Samples() = default;

	virtual void exportSamplesToCSV(std::ofstream& out) const = 0;
	virtual int getSampleCount() const = 0;
	virtual std::string getType() const = 0;
	virtual void addSample(std::string line) = 0;
};