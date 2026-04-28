#pragma once
#include <string>

class Samples
{
public:
	virtual ~Samples() = default;

	virtual void exportSamplesToCSV(const std::string& filename) const = 0;
	virtual int getSampleCount() const = 0;
	virtual std::string getType() const = 0;
};