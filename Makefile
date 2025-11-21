# Makefile for trie program
SHELL := /bin/bash

CXX = g++
CXXFLAGS = -O3 -march=native -funroll-loops -ffast-math -std=c++20 -Wall -Wextra

INCLUDES = -I Phase-1 -I Phase-1/inc -I Phase-1/nlohmann

PHASE1_SRC = $(wildcard Phase-1/src/*.cpp) Phase-1/SampleDriver.cpp

phase1: $(PHASE1_SRC)
	$(CXX) $(CXXFLAGS) $(INCLUDES) -o phase1 $(PHASE1_SRC)

clean:
	rm -f phase1

