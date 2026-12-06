#include "timer.h"

void Timer::start()
{
	startTime = std::chrono::steady_clock::now();
	endTime = std::chrono::steady_clock::now();
}
void Timer::stop()
{
	endTime = std::chrono::steady_clock::now();
}

// returns ms
int Timer::getElapsedTime() const
{
	auto elapsedTime = std::chrono::duration_cast<std::chrono::milliseconds>(endTime - startTime);
	return elapsedTime.count();
}