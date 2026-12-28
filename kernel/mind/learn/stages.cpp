#include "learn/stages.h"
#include <string.h>
#include <sstream>

namespace kilo {
namespace learn {

namespace {
uint64_t digest(const std::string& s) {  // (FNV-1a)
  uint64_t h = 14695981039346656037u;
  for (const char c : s) h = (h ^ (uint8_t)c) * 1099511628211u;
  return h;
}

bool like(const char* pattern, const char* name) {
  if (*pattern == 0) return *name == 0 || *name == '.';  // (the whole, or the table it is in)
  if (*pattern != '*') return *pattern == *name && like(pattern + 1, name + 1);
  for (const char* at = name;; at++) {
    if (like(pattern + 1, at)) return true;
    if (*at == 0) return false;
  }
}

template <class F>
void each_word(const char* list, F of) {
  std::istringstream in(list);
  for (std::string w; in >> w;) of(w);
}

std::string key(const streams::Learning& stage, uint32_t boot) { return std::string(stage.name) + " " + std::to_string(boot); }
}  // namespace

const streams::Learning* find_stage(const std::string& name) {
  for (const streams::Learning& s : streams::kLearning)
    if (name == s.name) return &s;
  return nullptr;
}

bool names(const char* list, const std::string& name) {
  bool named = false;
  each_word(list, [&](const std::string& w) {
    if (w[0] == '!') named = named && !like(w.c_str() + 1, name.c_str());
    else named = named || like(w.c_str(), name.c_str());
  });
  return named;
}

void Learner::now(Input what, const std::string& name, const std::string& value) {
  (what == Input::Recording ? recordings_ : what == Input::Rows ? rows_ : what == Input::Number ? numbers_ : code_)[name] = digest(value);
}

Learner::From Learner::from(const streams::Learning& stage, uint32_t boot) const {
  From f;
  for (const auto& [name, d] : numbers_)
    if (names(stage.goes_by, name)) f["number " + name] = d;
  const auto its = [&f](const std::map<std::string, uint64_t>& of, const std::string& whose, const char* what, size_t cut) {
    for (auto r = of.lower_bound(whose); r != of.end() && r->first.compare(0, whose.size(), whose) == 0; r++) f[what + r->first.substr(cut)] = r->second;
  };
  const std::string own = std::string(stage.name) + " ";
  its(code_, own, "code ", own.size());
  const std::string of_boot = " " + std::to_string(boot);
  if (!stage.all) {
    if (const auto r = recordings_.find(of_boot.substr(1)); r != recordings_.end()) f["recording" + of_boot] = r->second;
    // (the rows kept are those it made)
    each_word(stage.makes, [&](const std::string& w) {
      if (const auto r = rows_.find(w + of_boot); r != rows_.end()) f["rows " + r->first] = r->second;
    });
    return f;
  }
  each_word(stage.of, [&](const std::string& w) { its(rows_, w + " ", "rows ", 0); });
  return f;
}

bool Learner::due(const streams::Learning& stage, uint32_t boot, std::string* why) const {
  const auto was = made_.find(key(stage, boot));
  why->clear();
  if (was == made_.end()) {
    *why = "not made here before";
    return true;
  }
  const From is = from(stage, boot);
  int more = 0;
  const auto say = [&](const std::string& what, const char* how) {
    if (++more <= 3) *why += (why->empty() ? "" : ", ") + what + how;
  };
  for (const auto& [name, d] : is) {
    const auto before = was->second.find(name);
    if (before == was->second.end()) say(name, " is new");
    else if (before->second != d) say(name, " changed");
  }
  for (const auto& [name, d] : was->second)
    if (is.count(name) == 0) say(name, " is gone");
  if (more > 3) *why += " and " + std::to_string(more - 3) + " more";
  return more > 0;
}

void Learner::made(const streams::Learning& stage, uint32_t boot) { made_[key(stage, boot)] = from(stage, boot); }

// A line an input, and a line for each stage and boot that has the lines above it, less those a later one says anew: the boots of a
// stage have nearly all alike.
std::string Learner::text() const {
  std::ostringstream out;
  From last;
  for (const auto& [name, f] : made_) {
    for (const auto& [input, d] : last)
      if (f.count(input) == 0) out << "- " << input << "\n";
    for (const auto& [input, d] : f)
      if (const auto l = last.find(input); l == last.end() || l->second != d) out << "+ " << d << " " << input << "\n";
    out << "= " << name << "\n";
    last = f;
  }
  return out.str();
}

bool Learner::read(const std::string& text) {
  made_.clear();
  std::istringstream in(text);
  From f;
  for (std::string line; std::getline(in, line);) {
    if (line.size() < 3 || line[1] != ' ') return made_.clear(), false;
    const std::string rest = line.substr(2);
    if (line[0] == '=') made_[rest] = f;
    else if (line[0] == '-') f.erase(rest);
    else if (const size_t at = rest.find(' '); line[0] == '+' && at != std::string::npos) f[rest.substr(at + 1)] = strtoull(rest.c_str(), nullptr, 10);
    else return made_.clear(), false;
  }
  return true;
}

}  // namespace learn
}  // namespace kilo
