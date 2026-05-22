#include "csv_helpers.h"

string trim(const string& s)
{
	const size_t start = s.find_first_not_of(" \t\r\n");
	if (start == string::npos) return "";

	const size_t end = s.find_last_not_of(" \t\r\n");
	return s.substr(start, end - start + 1);
}

vector<string> splitCSV(const string& line)
{
	vector<string> result;
	stringstream ss(line);
	string cell;

	while (getline(ss, cell, ','))
	{
		result.push_back(trim(cell));
	}

	return result;
}

tyre parseTyre(const string& s)
{
	return static_cast<tyre>(std::stoi(trim(s)));
}
