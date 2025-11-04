# Makefile for trie program
SHELL := /bin/bash

# Compiler and flags
CXX = g++
CXXFLAGS = -g -Wall -Wextra -std=c++20 

#target for phase 1
phase1:
	$(CXX) $(CXXFLAGS) -o phase1 Phase-1/*.cpp SampleDriver.cpp
# pseudo shit


clean:
	rm -f phase1