#include "DataBinner.h"
#include <cmath>
#include <algorithm>

std::vector<BinStats> DataBinner::computeBinnedStats(
    const std::vector<double>& values, 
    const std::vector<double>& data,
    double minVal, double maxVal, double binWidth) {
    
    int nBins = (int)std::ceil((maxVal - minVal) / binWidth);
    std::vector<double> sumData(nBins, 0.0);
    std::vector<double> sumData2(nBins, 0.0);
    std::vector<int> counts(nBins, 0);
    
    for (size_t i = 0; i < values.size(); i++) {
        double v = values[i];
        double d = data[i];
        
        if (!std::isfinite(v) || !std::isfinite(d)) continue;
        if (v < minVal || v >= maxVal) continue;
        
        int b = (int)std::floor((v - minVal) / binWidth);
        if (b < 0 || b >= nBins) continue;
        
        sumData[b] += d;
        sumData2[b] += d * d;
        counts[b]++;
    }
    
    std::vector<BinStats> results;
    for (int b = 0; b < nBins; b++) {
        BinStats stat;
        stat.center = minVal + (b + 0.5) * binWidth;
        stat.count = counts[b];
        
        if (counts[b] > 0) {
            stat.mean = sumData[b] / counts[b];
            double variance = std::max(0.0, sumData2[b] / counts[b] - stat.mean * stat.mean);
            stat.stdDev = std::sqrt(variance);
        } else {
            stat.mean = NAN;
            stat.stdDev = NAN;
        }
        
        results.push_back(stat);
    }
    
    return results;
}
