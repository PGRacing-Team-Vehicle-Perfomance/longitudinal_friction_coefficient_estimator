#ifndef BINSTATS_H
#define BINSTATS_H

#include <vector>

struct BinStats {
    double center;
    double mean;
    double stdDev;
    int count;
};

class DataBinner {
public:
    // Compute binned statistics with standard deviation
    static std::vector<BinStats> computeBinnedStats(
        const std::vector<double>& values, 
        const std::vector<double>& data,
        double minVal, double maxVal, double binWidth);
};

#endif // BINSTATS_H
