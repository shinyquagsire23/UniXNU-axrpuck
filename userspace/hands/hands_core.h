// Finds hands in the two tracking cameras' pictures. The only part that knows the model; see README.md.
#pragma once
#include <string>
#include "hands_shared.h"
struct HandFinder;
HandFinder *hands_open(const std::string &models, int threads, std::string &error);     // null: error says why
void hands_find(HandFinder *finder, uint64_t ns, const uint8_t *left, const uint8_t *right, HandsResult &out);
