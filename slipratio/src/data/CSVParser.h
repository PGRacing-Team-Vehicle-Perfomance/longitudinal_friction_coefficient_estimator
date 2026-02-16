#ifndef CSVPARSER_H
#define CSVPARSER_H

#include <string>
#include <vector>

class CSVParser {
public:
    // Parse a CSV line into fields
    static std::vector<std::string> parseLine(const std::string& line);
    
    // Format a field for CSV output (with proper quoting/escaping)
    static std::string formatField(const std::string& field);
    
    // Strip BOM (Byte Order Mark) from beginning of string
    static std::string stripBOM(const std::string& s);
    
    // Convert string to double
    static bool toDouble(const std::string& s, double& v);
    
    // Find column index by matching any of the given keys
    static int findColByKey(const std::vector<std::string>& header, 
                           const std::vector<std::string>& keys);
    
    // Find ALL column indices matching any of the keys (for multiple sensors)
    static std::vector<int> findAllColsByKey(const std::vector<std::string>& header, 
                                             const std::vector<std::string>& keys);
};

#endif // CSVPARSER_H
