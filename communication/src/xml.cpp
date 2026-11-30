#include "kuka_bridge/xml.hpp"

#include <cctype>
#include <cstdint>

namespace kuka_bridge::xml {

namespace {

constexpr int kMaxDepth = 64;

bool startsWith(std::string_view s, std::size_t pos, std::string_view prefix) {
  return s.size() >= pos + prefix.size() && s.compare(pos, prefix.size(), prefix) == 0;
}

bool isNameChar(char c) {
  const auto u = static_cast<unsigned char>(c);
  return std::isalnum(u) != 0 || c == '_' || c == '-' || c == '.' || c == ':' || u >= 0x80;
}

bool isSpace(char c) { return c == ' ' || c == '\t' || c == '\r' || c == '\n'; }

std::string trim(std::string_view s) {
  std::size_t b = 0;
  std::size_t e = s.size();
  while (b < e && isSpace(s[b])) ++b;
  while (e > b && isSpace(s[e - 1])) --e;
  return std::string(s.substr(b, e - b));
}

void appendUtf8(std::string& out, std::uint32_t cp) {
  if (cp < 0x80) {
    out += static_cast<char>(cp);
  } else if (cp < 0x800) {
    out += static_cast<char>(0xC0 | (cp >> 6));
    out += static_cast<char>(0x80 | (cp & 0x3F));
  } else if (cp < 0x10000) {
    out += static_cast<char>(0xE0 | (cp >> 12));
    out += static_cast<char>(0x80 | ((cp >> 6) & 0x3F));
    out += static_cast<char>(0x80 | (cp & 0x3F));
  } else if (cp < 0x110000) {
    out += static_cast<char>(0xF0 | (cp >> 18));
    out += static_cast<char>(0x80 | ((cp >> 12) & 0x3F));
    out += static_cast<char>(0x80 | ((cp >> 6) & 0x3F));
    out += static_cast<char>(0x80 | (cp & 0x3F));
  }
}

// Decodes the predefined entities and numeric character references.
// Unknown entities are kept verbatim (lenient - robots are not browsers).
std::string decodeEntities(std::string_view s) {
  std::string out;
  out.reserve(s.size());
  for (std::size_t i = 0; i < s.size(); ++i) {
    if (s[i] != '&') {
      out += s[i];
      continue;
    }
    const std::size_t semi = s.find(';', i);
    if (semi == std::string_view::npos || semi - i > 10) {
      out += s[i];
      continue;
    }
    const std::string_view ent = s.substr(i + 1, semi - i - 1);
    if (ent == "lt") {
      out += '<';
    } else if (ent == "gt") {
      out += '>';
    } else if (ent == "amp") {
      out += '&';
    } else if (ent == "quot") {
      out += '"';
    } else if (ent == "apos") {
      out += '\'';
    } else if (!ent.empty() && ent[0] == '#') {
      std::uint32_t cp = 0;
      bool ok = ent.size() > 1;
      const bool hex = ok && (ent[1] == 'x' || ent[1] == 'X');
      for (std::size_t k = hex ? 2 : 1; ok && k < ent.size(); ++k) {
        const auto c = static_cast<unsigned char>(ent[k]);
        int digit = -1;
        if (std::isdigit(c) != 0) digit = c - '0';
        else if (hex && c >= 'a' && c <= 'f') digit = c - 'a' + 10;
        else if (hex && c >= 'A' && c <= 'F') digit = c - 'A' + 10;
        if (digit < 0) ok = false;
        else cp = cp * (hex ? 16U : 10U) + static_cast<std::uint32_t>(digit);
        if (cp > 0x10FFFF) ok = false;
      }
      if (hex && ent.size() == 2) ok = false;
      if (!ok) {
        out.append(s.substr(i, semi - i + 1));
      } else {
        appendUtf8(out, cp);
      }
    } else {
      out.append(s.substr(i, semi - i + 1));
    }
    i = semi;
  }
  return out;
}

class Parser {
 public:
  explicit Parser(std::string_view s) : s_(s) {}

  Element document() {
    skipMisc();
    if (!peek('<')) fail("expected root element");
    Element root = element(0);
    skipMisc();
    if (pos_ != s_.size()) fail("unexpected content after root element");
    return root;
  }

 private:
  [[noreturn]] void fail(const std::string& what) const {
    throw ParseError("XML parse error at offset " + std::to_string(pos_) + ": " + what);
  }

  bool peek(char c) const { return pos_ < s_.size() && s_[pos_] == c; }

  void expect(char c) {
    if (!peek(c)) fail(std::string("expected '") + c + "'");
    ++pos_;
  }

  void skipSpace() {
    while (pos_ < s_.size() && isSpace(s_[pos_])) ++pos_;
  }

  void skipPast(std::string_view terminator) {
    const std::size_t end = s_.find(terminator, pos_);
    if (end == std::string_view::npos) fail("unterminated construct");
    pos_ = end + terminator.size();
  }

  // Skips whitespace, XML declarations, comments and DOCTYPE outside the root.
  void skipMisc() {
    for (;;) {
      skipSpace();
      if (startsWith(s_, pos_, "<?")) {
        skipPast("?>");
      } else if (startsWith(s_, pos_, "<!--")) {
        skipPast("-->");
      } else if (startsWith(s_, pos_, "<!")) {
        skipPast(">");
      } else {
        return;
      }
    }
  }

  std::string name() {
    const std::size_t start = pos_;
    while (pos_ < s_.size() && isNameChar(s_[pos_])) ++pos_;
    if (pos_ == start) fail("expected a name");
    return std::string(s_.substr(start, pos_ - start));
  }

  Element element(int depth) {
    if (depth > kMaxDepth) fail("nesting too deep");
    expect('<');
    Element e(name());

    // attributes
    for (;;) {
      skipSpace();
      if (startsWith(s_, pos_, "/>")) {
        pos_ += 2;
        return e;
      }
      if (peek('>')) {
        ++pos_;
        break;
      }
      std::string key = name();
      skipSpace();
      expect('=');
      skipSpace();
      if (pos_ >= s_.size() || (s_[pos_] != '"' && s_[pos_] != '\'')) fail("expected quoted attribute value");
      const char quote = s_[pos_++];
      const std::size_t end = s_.find(quote, pos_);
      if (end == std::string_view::npos) fail("unterminated attribute value");
      e.attributes.emplace_back(std::move(key), decodeEntities(s_.substr(pos_, end - pos_)));
      pos_ = end + 1;
    }

    // content
    std::string text;
    for (;;) {
      if (pos_ >= s_.size()) fail("unexpected end of document inside <" + e.name + ">");
      if (startsWith(s_, pos_, "</")) {
        pos_ += 2;
        const std::string closing = name();
        if (closing != e.name) fail("mismatched closing tag </" + closing + "> for <" + e.name + ">");
        skipSpace();
        expect('>');
        break;
      }
      if (startsWith(s_, pos_, "<!--")) {
        skipPast("-->");
      } else if (startsWith(s_, pos_, "<![CDATA[")) {
        const std::size_t begin = pos_ + 9;
        const std::size_t end = s_.find("]]>", begin);
        if (end == std::string_view::npos) fail("unterminated CDATA");
        text.append(s_.substr(begin, end - begin));
        pos_ = end + 3;
      } else if (startsWith(s_, pos_, "<?")) {
        skipPast("?>");
      } else if (peek('<')) {
        e.children.push_back(element(depth + 1));
      } else {
        const std::size_t end = s_.find('<', pos_);
        if (end == std::string_view::npos) fail("unexpected end of document");
        text += decodeEntities(s_.substr(pos_, end - pos_));
        pos_ = end;
      }
    }
    e.text = trim(text);
    return e;
  }

  std::string_view s_;
  std::size_t pos_ = 0;
};

void serializeInto(const Element& e, std::string& out) {
  out += '<';
  out += e.name;
  for (const auto& [key, value] : e.attributes) {
    out += ' ';
    out += key;
    out += "=\"";
    out += escape(value);
    out += '"';
  }
  if (e.text.empty() && e.children.empty()) {
    out += "/>";
    return;
  }
  out += '>';
  out += escape(e.text);
  for (const auto& c : e.children) serializeInto(c, out);
  out += "</";
  out += e.name;
  out += '>';
}

}  // namespace

// ---------------------------------------------------------------- Element

const std::string* Element::attribute(std::string_view key) const {
  for (const auto& [k, v] : attributes) {
    if (k == key) return &v;
  }
  return nullptr;
}

const Element* Element::child(std::string_view child_name) const {
  for (const auto& c : children) {
    if (c.name == child_name) return &c;
  }
  return nullptr;
}

Element& Element::addChild(std::string child_name) {
  children.emplace_back(std::move(child_name));
  return children.back();
}

Element& Element::setAttribute(std::string key, std::string value) {
  for (auto& [k, v] : attributes) {
    if (k == key) {
      v = std::move(value);
      return *this;
    }
  }
  attributes.emplace_back(std::move(key), std::move(value));
  return *this;
}

Element& Element::setText(std::string value) {
  text = std::move(value);
  return *this;
}

std::optional<std::string> Element::value(std::string_view path) const {
  const Element* current = this;
  while (!path.empty()) {
    const std::size_t slash = path.find('/');
    const std::string_view segment = path.substr(0, slash);
    path = (slash == std::string_view::npos) ? std::string_view{} : path.substr(slash + 1);

    if (!segment.empty() && segment[0] == '@') {
      if (!path.empty()) return std::nullopt;  // attribute must be last
      const std::string* a = current->attribute(segment.substr(1));
      if (a == nullptr) return std::nullopt;
      return *a;
    }
    current = current->child(segment);
    if (current == nullptr) return std::nullopt;
  }
  return current->text;
}

// --------------------------------------------------------------- functions

Element parse(std::string_view document) { return Parser(document).document(); }

std::string serialize(const Element& element) {
  std::string out;
  serializeInto(element, out);
  return out;
}

std::string escape(std::string_view raw) {
  std::string out;
  out.reserve(raw.size());
  for (const char c : raw) {
    switch (c) {
      case '&': out += "&amp;"; break;
      case '<': out += "&lt;"; break;
      case '>': out += "&gt;"; break;
      case '"': out += "&quot;"; break;
      case '\'': out += "&apos;"; break;
      default: out += c; break;
    }
  }
  return out;
}

// ----------------------------------------------------------- StreamFramer

StreamFramer::StreamFramer(std::size_t max_buffer_bytes) : max_buffer_bytes_(max_buffer_bytes) {}

void StreamFramer::feed(const char* data, std::size_t size) {
  buffer_.append(data, size);
  if (buffer_.size() > max_buffer_bytes_) {
    buffer_.clear();
    overflowed_ = true;
  }
}

void StreamFramer::reset() {
  buffer_.clear();
  overflowed_ = false;
}

std::optional<std::string> StreamFramer::next() {
  const std::string_view s = buffer_;
  std::size_t pos = 0;

  for (;;) {
    const std::size_t lt = s.find('<', pos);
    if (lt == std::string_view::npos) {
      buffer_.clear();  // only junk (e.g. CR/LF) left
      return std::nullopt;
    }

    // Top-level constructs that are not elements.
    std::string_view terminator;
    if (startsWith(s, lt, "<?")) terminator = "?>";
    else if (startsWith(s, lt, "<!--")) terminator = "-->";
    else if (startsWith(s, lt, "<!")) terminator = ">";
    else if (startsWith(s, lt, "</")) terminator = ">";  // stray closing tag
    if (!terminator.empty()) {
      const std::size_t end = s.find(terminator, lt + 2);
      if (end == std::string_view::npos) {
        buffer_.erase(0, lt);
        return std::nullopt;
      }
      pos = end + terminator.size();
      continue;
    }

    // Scan one element, tracking nesting depth.
    const std::size_t start = lt;
    std::size_t i = lt;
    int depth = 0;
    while (true) {
      const std::size_t tag = s.find('<', i);
      if (tag == std::string_view::npos) break;  // incomplete
      i = tag;

      std::string_view skip_to;
      std::size_t skip_from = 0;
      if (startsWith(s, i, "<!--")) { skip_to = "-->"; skip_from = i + 4; }
      else if (startsWith(s, i, "<![CDATA[")) { skip_to = "]]>"; skip_from = i + 9; }
      else if (startsWith(s, i, "<?")) { skip_to = "?>"; skip_from = i + 2; }
      else if (startsWith(s, i, "<!")) { skip_to = ">"; skip_from = i + 2; }
      if (!skip_to.empty()) {
        const std::size_t end = s.find(skip_to, skip_from);
        if (end == std::string_view::npos) break;  // incomplete
        i = end + skip_to.size();
        continue;
      }

      // Find the end of the tag, honouring quoted attribute values.
      std::size_t j = i + 1;
      char quote = 0;
      for (; j < s.size(); ++j) {
        const char c = s[j];
        if (quote != 0) {
          if (c == quote) quote = 0;
        } else if (c == '"' || c == '\'') {
          quote = c;
        } else if (c == '>') {
          break;
        }
      }
      if (j >= s.size()) break;  // incomplete

      const bool closing = s[i + 1] == '/';
      const bool self_closing = !closing && s[j - 1] == '/';
      if (closing) --depth;
      else if (!self_closing) ++depth;
      i = j + 1;

      if (depth <= 0) {
        std::string element(s.substr(start, i - start));
        buffer_.erase(0, i);
        return element;
      }
    }

    buffer_.erase(0, start);  // keep the incomplete element, drop junk before it
    return std::nullopt;
  }
}

}  // namespace kuka_bridge::xml
