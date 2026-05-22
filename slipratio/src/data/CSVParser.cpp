#include "CSVParser.h"
#include <cctype>
#include <stdexcept>

std::vector<std::string> CSVParser::parseLine(const std::string& line) {
    std::vector<std::string> out;
    std::string cur;
    bool inQuotes = false;

    for (size_t i = 0; i < line.size(); i++) {
        char c = line[i];
        if (c == '"') {
            if (inQuotes && i + 1 < line.size() && line[i + 1] == '"') {
                cur.push_back('"');
                i++;
            }
            else {
                inQuotes = !inQuotes;
            }
        }
        else if (c == ',' && !inQuotes) {
            out.push_back(cur);
            cur.clear();
        }
        else {
            cur.push_back(c);
        }
    }
    out.push_back(cur);
    return out;
}

std::string CSVParser::formatField(const std::string& field) {
    // Check if field needs quoting (contains comma, quote, or newline)
    bool needsQuoting = false;
    for (size_t i = 0; i < field.size(); i++) {
        char c = field[i];
        if (c == ',' || c == '"' || c == '\n' || c == '\r') {
            needsQuoting = true;
            break;
        }
    }
    
    if (!needsQuoting) {
        return field;
    }
    
    // Escape quotes by doubling them and wrap in quotes
    std::string escaped = "\"";
    for (size_t i = 0; i < field.size(); i++) {
        char c = field[i];
        if (c == '"') {
            escaped += "\"\"";  // Double the quote
        } else {
            escaped += c;
        }
    }
    escaped += "\"";
    return escaped;
}

std::string CSVParser::stripBOM(const std::string& s) {
    if (s.size() >= 3 && (unsigned char)s[0] == 0xEF && 
        (unsigned char)s[1] == 0xBB && (unsigned char)s[2] == 0xBF)
        return s.substr(3);
    return s;
}

bool CSVParser::toDouble(const std::string& s, double& v) {
    std::string t = s;
    while (!t.empty() && std::isspace((unsigned char)t.front())) t.erase(t.begin());
    while (!t.empty() && std::isspace((unsigned char)t.back())) t.pop_back();
    if (t.empty()) return false;
    try {
        v = std::stod(t);
        return true;
    }
    catch (...) {
        return false;
    }
}

int CSVParser::findColByKey(const std::vector<std::string>& header, 
                           const std::vector<std::string>& keys) {
    for (size_t i = 0; i < header.size(); i++) {
        for (const std::string& k : keys) {
            if (header[i].find(k) != std::string::npos) return (int)i;
        }
    }
    return -1;
}

std::vector<int> CSVParser::findAllColsByKey(const std::vector<std::string>& header, 
                                             const std::vector<std::string>& keys) {
    std::vector<int> cols;
    for (size_t i = 0; i < header.size(); i++) {
        for (const std::string& k : keys) {
            if (header[i].find(k) != std::string::npos) {
                cols.push_back((int)i);
                break;  // Don't add same column multiple times
            }
        }
    }
    return cols;
}
