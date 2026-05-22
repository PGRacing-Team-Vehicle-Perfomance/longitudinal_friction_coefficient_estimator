#pragma once
#include <sstream>
#include <string>
#include <vector>
#include "types.h"

using namespace std;

string trim(const string& s);
vector<string> splitCSV(const string& line);
tyre parseTyre(const string& s);
