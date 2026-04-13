#include "Levitator.h"
#include <math.h>

void printV2(const char* str) {
	printf("%s\n", str);
}

namespace microTimer {
	static DWORD uGetTime(DWORD baseTime = 0) {
		LARGE_INTEGER nFreq, currentTime;
		DWORD dwTime;

		QueryPerformanceFrequency(&nFreq);
		QueryPerformanceCounter(&currentTime);
		dwTime = (DWORD)(currentTime.QuadPart * 1000000 / nFreq.QuadPart);

		return dwTime - baseTime;
	}

	static void uWait(DWORD waitTime) {
		DWORD currentTime = uGetTime();
		while (waitTime > uGetTime(currentTime)) { ; }
	}

	static void keepUpdatePeriod(DWORD updatePeriod) {
		static DWORD prevTime = 0;
		DWORD currentTime = microTimer::uGetTime();
		while (currentTime - prevTime < updatePeriod) {
			currentTime = microTimer::uGetTime();
		}
		prevTime = currentTime;
	}
};


Levitator::Levitator(int* boardIDsIn, float* matBoardToWorldIn, int numBoardsIn, bool printIn, int update_rate_in) {
	if (print) { printf("Connecting to board..."); };
	numBoards = numBoardsIn;
	boardIDs = (int*)malloc(sizeof(int) * numBoards);
	memcpy(boardIDs, boardIDsIn, sizeof(int) * numBoards);
	matBoardToWorld = (float*)malloc(16 * sizeof(float) * numBoards);
	memcpy(matBoardToWorld, matBoardToWorldIn, 16 * sizeof(float) * numBoards);
	numTransducers = numBoards * 256;

	print = printIn;
	update_rate = update_rate_in;

	if (print) { printf("Connected to Board\n"); };

}

int Levitator::init_driver() {
	AsierInho_V2::RegisterPrintFuncs(printV2, printV2, printV2);
	AsierInho_V2::AsierInhoBoard_V2* driver = AsierInho_V2::createAsierInho();
	this->driver = driver;

	if (!driver->connect(numBoards, boardIDs, matBoardToWorld))
		printf("Failed to connect to board. \n");
	//Read parameters to be used for the solver
	transducerPositions = new float[numTransducers * 3];
	transducerNormals = new float[numTransducers * 3];
	amplitudeAdjust = new float[numTransducers];
	mappings = new int[numTransducers];
	phaseDelays = new int[numTransducers];

	phases_disc = new unsigned char[256 * numBoards];
	amplitudes_disc = new unsigned char[256 * numBoards];
	memset(&phases_disc[0], 0, 256 * numBoards * sizeof(unsigned char));
	memset(&amplitudes_disc[0], 0, 256 * numBoards * sizeof(unsigned char));


	driver->readParameters(transducerPositions, transducerNormals, mappings, phaseDelays, amplitudeAdjust, &numDiscreteLevels);


	// disc (AsierInho V1) disabled: its API only supports 2 boards.
	// Discretization is now done inline in sendMessages using
	// mappings, phaseDelays, and numDiscreteLevels from driver->readParameters.
	//disc = AsierInho::createAsierInho();
	//if (numBoards > 1) {
	//	bool x = disc->connect(AsierInho::BensDesign, boardIDs[0], boardIDs[1]);
	//}
	//else {
	//	bool x = disc->connect(AsierInho::BensDesign, boardIDs[0]);
	//}
	//disc->disconnect();

	//float* trans = this->getTransducerPositions(); //Print Transducers
	//printf("%d\n", this->getNumTransducers());
	//for (int i = 0; i < 3*this->getNumTransducers(); i+=3) {
	//	printf("%d, %f, %f, %f \n",i/3, trans[i], trans[i+1], trans[i+2]);
	//}

	int div = 40000 / update_rate;
	this->sendNewDivider(div);

	return 0;
}

int Levitator::setFrameRate(int frameRate) {
	update_rate = frameRate;
	int div = 40000 / update_rate;
	this->sendNewDivider(div);
	return frameRate;
}

int Levitator::sendNewDivider(unsigned int newDivider) {



	unsigned char* dividerMessage = new unsigned char[2 * 256 * numBoards];
	memset(dividerMessage, 0, 512 * numBoards * sizeof(unsigned char));

	for (int b = 0; b < numBoards; b++) {
		memcpy(&dividerMessage[512 * b], &phases_disc[256 * b], 256 * sizeof(unsigned char));
		memcpy(&dividerMessage[512 * b + 256], &amplitudes_disc[256 * b], 256 * sizeof(unsigned char));
	}


	for (int b = 0; b < numBoards; b++) {
		int divider = newDivider;
		dividerMessage[512 * b + 0] = 128;
		
		for (int bit = 0; bit < 8; bit++) {
			dividerMessage[512 * b + 26 + bit] = 128 * (divider % 2);
			divider /= 2;
		}
		dividerMessage[512 * b + 34] = 128;
	}
	driver->updateMessage(dividerMessage);
	delete[] dividerMessage;
	return 0;

}


int Levitator::sendMessages(float* phases, float* amplitudes, float relative_amp, int num_geometriesIn, int sleep_ms, bool loop, int num_loops) {
	num_geometries = num_geometriesIn;
	//unsigned char phases_disc[512], amplitudes_disc[512];

	int numUpdateGeometries = 32;
	if (num_geometries < numUpdateGeometries) {
		numUpdateGeometries = num_geometries;
	}

	// See Bk2. Pg 70
	int number_of_packages = num_geometries / numUpdateGeometries;
	if (number_of_packages * numUpdateGeometries < num_geometries) {
		number_of_packages++;
	}

	//unsigned char* messages = new unsigned char[2 * numUpdateGeometries * number_of_packages * numTransducers];
	unsigned char* messages = new unsigned char[2 * num_geometries * (256 * numBoards)];
	unsigned char* initMessage = new unsigned char[2 * (256 * numBoards)];

	int geometry = 0;
	for (int p = 0; p < number_of_packages; p++) { //iterate over the packages to send at once
		int numGeometriesPerPackage = min(numUpdateGeometries, num_geometries - geometry);
		for (int g = 0; g < numGeometriesPerPackage; g++) { //
			// Inline discretization (replaces disc->discretizePhases/Amplitudes)
			float* geoPhases = &(phases[geometry * numTransducers]);
			float* geoAmps = amplitudes ? &(amplitudes[geometry * numTransducers]) : nullptr;

			// Discretize phases and amplitudes per transducer
			for (int i = 0; i < numTransducers; i++) {
				// Phase: [0, 2*PI) -> [0, numDiscreteLevels-1], apply phaseDelays
				float normPhase = geoPhases[i] / (2.0f * 3.14159265358979f);
				normPhase = normPhase - floorf(normPhase);  // wrap to [0, 1)
				int dp = (int)(normPhase * numDiscreteLevels) + phaseDelays[i];
				dp = ((dp % numDiscreteLevels) + numDiscreteLevels) % numDiscreteLevels;
				phases_disc[i] = (unsigned char)dp;

				// Amplitude: [0, 1] -> [0, 63]
				if (geoAmps) {
					int da = (int)(geoAmps[i] * 63.0f + 0.5f);
					if (da < 0) da = 0;
					if (da > 63) da = 63;
					amplitudes_disc[i] = (unsigned char)da;
				} else {
					int da = (int)(relative_amp * 63.0f + 0.5f);
					if (da < 0) da = 0;
					if (da > 63) da = 63;
					amplitudes_disc[i] = (unsigned char)da;
				}
			}

			// Pack into messages with PIN mapping (per board)
			int package_index = p * 2 * numUpdateGeometries * 256 * numBoards;
			for (int b = 0; b < numBoards; b++) {
				int offset = package_index + (256 * 2) * (numGeometriesPerPackage * b + g);
				// Zero out this board's slot
				memset(&messages[offset], 0, 512);
				for (int t = 0; t < 256; t++) {
					int srcIdx = b * 256 + t;
					int pinIdx = mappings[srcIdx] % 256;
					messages[offset + pinIdx] = phases_disc[srcIdx];
					messages[offset + 256 + pinIdx] = amplitudes_disc[srcIdx];
				}
				messages[offset] |= 0x80;  // start bit
			}

			if (p == 0 && g == 0) {
				for (int b = 0; b < numBoards; b++) {
					memset(&initMessage[512 * b], 0, 512);
					for (int t = 0; t < 256; t++) {
						int srcIdx = b * 256 + t;
						int pinIdx = mappings[srcIdx] % 256;
						initMessage[512 * b + pinIdx] = phases_disc[srcIdx];
						initMessage[512 * b + 256 + pinIdx] = amplitudes_disc[srcIdx];
					}
					initMessage[512 * b] |= 0x80;  // start bit
				}
			}
			geometry++;
		}
	}
	

	driver->updateMessage(&initMessage[0]);


	DWORD waitingPeriod = numUpdateGeometries * (1000000 / update_rate);
	DWORD lastUpdate = microTimer::uGetTime();
	DWORD currentTime = lastUpdate;
	DWORD start = microTimer::uGetTime();

	bool in_loop = false;
	int l = 0;
	if (num_loops > 0) { loop = true; }
	while (loop || !in_loop) {
		for (int g = 0; g < num_geometries; g += numUpdateGeometries) {
			// wait a while 
			/*do {
				currentTime = microTimer::uGetTime();
			} while (currentTime - lastUpdate < waitingPeriod);*/
			// send messages to the boards
			int numMessagesToSend = min(numUpdateGeometries, num_geometries - g);
			driver->updateMessages(&messages[2 * g * numTransducers], numMessagesToSend);
			waitingPeriod = numMessagesToSend * (1000000 / update_rate);
			// get the current time
			lastUpdate = microTimer::uGetTime();
		}
		in_loop = true;
		l++;
		if (l > 0 && l >= num_loops) { loop = false; }
	}
	DWORD end = microTimer::uGetTime();
	if (print) { printf("Estimated frame rate is %f Hz\n", l*num_geometries * 1000000.f / (end - start)); }

	return 0;
}

int Levitator::TurnOff() {
	driver->turnTransducersOff();
	return 0;
}

int Levitator::Disconnect() {
	driver->turnTransducersOff();
	Sleep(100);
	driver->disconnect();
	delete driver;
	return 0;
}

extern "C" {
	__declspec(dllexport) void* connect_to_levitator(int* boardIDsIn, float* matBoardToWorldIn, int numBoardsIn, bool print) { 
		Levitator* lev = new Levitator(boardIDsIn, matBoardToWorldIn, numBoardsIn, print);
		lev->init_driver();
		return lev;
		//return new Levitator;
	}

	__declspec(dllexport) int send_message (void* levitator_ptr, float* phases, float* amplitudes, float relative_amp, int num_geometries, int sleep_ms, bool loop, int num_loops) {
		try
		{
			Levitator* leviator = reinterpret_cast<Levitator*>(levitator_ptr);
			return leviator->sendMessages(phases, amplitudes, relative_amp, num_geometries,sleep_ms,loop, num_loops);
		}
		catch (...)
		{
			return -1; //assuming -1 is an error condition. 
		}
	}

	__declspec(dllexport) int disconnect(void* levitator_ptr) {
		{
			try
			{
				Levitator* leviator = reinterpret_cast<Levitator*>(levitator_ptr);
				return leviator->Disconnect();
			}
			catch (...)
			{
				return -1; //assuming -1 is an error condition. 
			}
		}
	}

	__declspec(dllexport) int turn_off(void* levitator_ptr) {
		{
			try
			{
				Levitator* leviator = reinterpret_cast<Levitator*>(levitator_ptr);
				return leviator->TurnOff();
			}
			catch (...)
			{
				return -1; //assuming -1 is an error condition. 
			}
		}
	}

	__declspec(dllexport) int set_new_frame_rate(void* levitator_ptr, int frame_rate) {
		{
			try
			{
				Levitator* leviator = reinterpret_cast<Levitator*>(levitator_ptr);
				return leviator->setFrameRate(frame_rate);
			}
			catch (...)
			{
				return -1; //assuming -1 is an error condition. 
			}
		}
	}
	

}