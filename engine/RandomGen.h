#pragma once
#include <iostream>
#include <random>

class RandomGenerator
{
public:
	RandomGenerator() = default;
	~RandomGenerator() = default;

	static int getRandomInt(int min, int max);
	static float getRandomFloat(float min, float max);

private:

};