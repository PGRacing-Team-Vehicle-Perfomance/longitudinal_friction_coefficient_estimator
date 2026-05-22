#include "ui.h"

#define MENU_CAR_COUNT savedCars.size()
#define MENU_ADD savedCars.size() + 1
#define MENU_DELETE savedCars.size() + 2
#define MENU_COMPARE savedCars.size() + 3
#define MENU_PREPROCESS savedCars.size() + 4
#define MENU_TELEMETRY savedCars.size() + 5
#define MENU_QUIT savedCars.size() + 6

#define CAR_MENU_VIEW_DETAILS 1
#define CAR_MENU_FILE_ANALYSIS 2
#define CAR_MENU_EXPORT_SAMPLES 3
#define CAR_MENU_PLOTS 4
#define CAR_MENU_QUIT 5

#define ALL_FILES "*** ALL FILES ***"

using namespace std;
namespace fs = filesystem;

vector<string> ui::getSavedCars()
{
    vector<string> cars;

    try {
        if (!fs::exists(CAR_DATA_DIR) || !fs::is_directory(CAR_DATA_DIR)) {
            return cars;
        }

        for (const auto& entry : fs::directory_iterator(CAR_DATA_DIR)) {
            if (entry.is_regular_file() && entry.path().extension() == ".car") {
                cars.push_back(entry.path().stem().string());
            }
        }
    }
    catch (...) {
    }

    return cars;
}

vector<string> ui::getFileList()
{
    vector<string> files;

    try {
        if (!fs::exists(INPUT_FILES_DIR) || !fs::is_directory(INPUT_FILES_DIR)) {
            fs::create_directory(INPUT_FILES_DIR);
            return files;
        }

        for (const auto& entry : fs::directory_iterator(INPUT_FILES_DIR)) {
            if (entry.is_regular_file() && entry.path().extension() == ".csv") {
                files.push_back(entry.path().filename().string());
            }
        }

        sort(files.begin(), files.end());
    }
    catch (...) {
    }

    return files;
}

string ui::getCarFilePath(const string& carName)
{
    return string(CAR_DATA_DIR) + "/" + carName + ".car";
}

bool ui::deleteCarData(const std::string& carName)
{
    return remove(getCarFilePath(carName).c_str()) == 0;
}

void ui::deleteCar()
{
    if (savedCars.empty()) {
        cout << "No cars to delete.\n";
        return ;
    }

    cout << "Select car to delete:\n";
    for (size_t i = 0; i < savedCars.size(); i++) {
        cout << (i + 1) << " - " << savedCars[i] << "\n";
    }
    cout << "Choice: ";
    int delChoice;
    cin >> delChoice;
    cin.ignore();

    if (delChoice < 1 || delChoice >(int)savedCars.size()) {
        cout << "Invalid choice.\n";
        return ;
    }

    cout << "Delete car '" << savedCars[delChoice - 1] << "'? (y/n): ";
    char confirm;
    cin >> confirm;

    if (confirm == 'y' || confirm == 'Y') {
        if (deleteCarData(savedCars[delChoice - 1])) {
            cout << "Car deleted successfully.\n";
        }
        else {
            cout << "Failed to delete car.\n";
        }
    }
    return ;
}

string ui::getInputFile()
{
	fileList = getFileList();
    if (fileList.empty()) {
        cerr << "No input files found in '" << INPUT_FILES_DIR << "/' folder.\n";
        cerr << "Please add CSV files to the '" << INPUT_FILES_DIR << "' directory.\n";
        return string(); // TODO: empty value handling
    }

    cout << "\nAvailable input files:\n";
    for (size_t i = 0; i < fileList.size(); i++) {
        cout << (i + 1) << " - " << fileList[i] << "\n";
    }
    cout << (fileList.size() + 1) << " - *** PROCESS ALL FILES ***\n";
    cout << "\nSelect input file (or all): ";

    int fileChoice;
    cin >> fileChoice;
    cin.ignore();

    bool processAllFiles = (fileChoice == (int)fileList.size() + 1);
    vector<string> filesToProcess;

    if (processAllFiles) 
    {
        return ALL_FILES;
    }
    else {
        if (fileChoice < 1 || fileChoice >(int)fileList.size()) {
            cout << "Invalid choice.\n";
            return string();
        }
        cout << "Opening: " << fileList[fileChoice - 1] << "\n\n";
		return fileList[fileChoice - 1];
    }
}

void ui::carMenuAnalysis(car* Car)
{
    string inputFile = getInputFile();
    if (inputFile.empty()) return;
    else if (inputFile == ALL_FILES)
    {
        for (const auto& file : fileList)
        {
            cout << "Processing: " << file << "\n";

            file_analysis analysis(Car, file);
            analysis.stateGateway();
        }
    }
    else
    {
        cout << "Processing: " << inputFile << "\n";
        file_analysis analysis(Car, inputFile);
        analysis.stateGateway();
    }
}

void ui::carMenu(car* Car)
{
	// TODO: implement car menu - view details, perform analysis, export data, view plots etc.
	cout << "Car Menu for " << (*Car).getName() << "\n";
	cout << CAR_MENU_VIEW_DETAILS << " - View car details\n";
	cout << CAR_MENU_FILE_ANALYSIS << " - Perform file analysis\n";
	cout << CAR_MENU_EXPORT_SAMPLES << " - Export samples to CSV\n";
	cout << CAR_MENU_PLOTS << " - View plots\n";
	cout << CAR_MENU_QUIT << " - Return to main menu\n";

    
	cout << "Select option: ";
    int choice;
    cin >> choice;
	cin.ignore();

    switch (choice) {
    case CAR_MENU_VIEW_DETAILS:
		(*Car).printDetails();
        carMenu(Car);
        break;
    case CAR_MENU_FILE_ANALYSIS:
        carMenuAnalysis(Car);
        carMenu(Car); // return to Car Menu after performed action
        break;
    case CAR_MENU_EXPORT_SAMPLES:
		(*Car).exportSamples();
        carMenu(Car);
        break;
    case CAR_MENU_PLOTS:
        // TODO: display plots
        carMenu(Car);
        break;
    case CAR_MENU_QUIT:
		(*Car).exportCarData(); // save car data on exit
        return;
    }
}

void ui::mainMenu()
{
    cout << "=== Slip Ratio Analysis Tool ===\n\n";

    savedCars = getSavedCars();

    cout << "Available cars:\n";
    for (size_t i = 0; i < MENU_CAR_COUNT; i++) {
        cout << (i + 1) << " - " << savedCars[i] << "\n";
    }
    cout << (MENU_ADD) << " - Add new car\n";
    cout << (MENU_DELETE) << " - Delete a car\n";
    cout << (MENU_COMPARE) << " - Compare cars\n";
    cout << (MENU_PREPROCESS) << " - Preprocess input file\n";
    cout << (MENU_TELEMETRY) << " - Telemetry Viewer\n";
    cout << (MENU_QUIT) << " - Quit\n\n";

    cout << "Select option: ";
    int choice;
    cin >> choice;
    cin.ignore();

    if (choice == MENU_QUIT)
    {
		cout << "Exiting...\n";
        return;
    }
    else if (choice == MENU_TELEMETRY)
    {
		// TODO: telemetry viewer
        return;
    }
    else if (choice == MENU_PREPROCESS)
    {
		// TODO: preprocess input files
        return;
    }
    else if (choice == MENU_COMPARE)
    {
        // TODO: compare cars
        return;
    }
    else if (choice == MENU_DELETE)
    {
        deleteCar();
        mainMenu(); // return to main menu after the action is performed
        return;
    }
    else if (choice == MENU_ADD)
    {
        cout << "Enter new car name: ";
		string newCarName;
        getline(cin, newCarName);

        if (find(savedCars.begin(), savedCars.end(), newCarName) != savedCars.end()) {
            cout << "Car with this name already exists!\n";
        }
        else
        {
			car newCar(newCarName, VEHICLE_MASS_KG, WHEELBASE_M, CG_HEIGHT_M, CG_DIST_FRONT, USE_KNOWN_DOWNFORCE ? AERO_CLA : NOT_DEFINED, USE_KNOWN_DOWNFORCE ? AERO_DIST_FRONT : NOT_DEFINED , USE_KNOWN_DRAG ? AERO_CDA : NOT_DEFINED);
            carMenu(&newCar);
        }
        mainMenu();
		return;
    }
    else if (choice >= 1 && choice <= MENU_CAR_COUNT)
    {
		car selectedCar(savedCars[choice - 1]);
		carMenu(&selectedCar);
		mainMenu();
		return;
    }
    else
    {
        cout << "Invalid option. Please try again.\n";
    }
}
