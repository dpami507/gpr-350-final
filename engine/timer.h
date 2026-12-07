#pragma once
#include <chrono>

class Timer
{
public:
	Timer() = default;
	~Timer() = default;
	void start();
	void stop();

	// returns ms
	int getElapsedTime() const;
private:
	std::chrono::steady_clock::time_point startTime;
	std::chrono::steady_clock::time_point endTime;
};