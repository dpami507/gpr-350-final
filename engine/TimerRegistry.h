#pragma once
#include <iostream>
#include <vector>
#include <unordered_map>
#include <string>
#include <algorithm>

#include "timer.h"
#include <imgui.h>

class TimerRegistry
{
public:
	TimerRegistry();
	~TimerRegistry();

	void createTimer(const std::string& key)
	{
		mTimerRegistry[key] = Timer();
	}
	void startTimer(const std::string& key)
	{
		mTimerRegistry[key].start();
	}
	void stopTimer(const std::string& key)
	{
		mTimerRegistry[key].stop();
	}
	void ImGUI()
	{
		std::vector<std::pair<std::string, Timer>> sortedVec(mTimerRegistry.begin(), mTimerRegistry.end());

		std::sort(sortedVec.begin(), sortedVec.end(),
			[](const std::pair<std::string, Timer>& a, 
				const std::pair<std::string, Timer>& b) 
			{ 
					return a.second.getElapsedTime() > b.second.getElapsedTime();
			}
		);

		for (auto& r : sortedVec)
		{
			std::string text = r.first + ": " + std::to_string(r.second.getElapsedTime()) + "ms";
			ImGui::Text(text.c_str());
		}
	}

private:
	std::unordered_map<std::string, Timer> mTimerRegistry;
};

TimerRegistry::TimerRegistry()
{
}

TimerRegistry::~TimerRegistry()
{
}