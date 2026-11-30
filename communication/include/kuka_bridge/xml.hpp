// Minimal XML support for the KUKA Ethernet KRL (EKI) protocol.
//
// EKI exchanges small, flat XML documents over a raw TCP stream without any
// length prefix or delimiter. This header provides:
//   * Element      - a tiny DOM node (name, attributes, text, children)
//   * parse()      - parses one document into an Element tree
//   * serialize()  - writes an Element tree back to compact XML
//   * StreamFramer - cuts a TCP byte stream into complete top-level elements
//
// Only the XML subset used by EKI is supported (no namespaces, no DTD
// processing). Comments, processing instructions and CDATA are handled.
#pragma once

#include <cstddef>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace kuka_bridge::xml {

class ParseError : public std::runtime_error {
 public:
  using std::runtime_error::runtime_error;
};

struct Element {
  std::string name;
  std::vector<std::pair<std::string, std::string>> attributes;  // keeps order
  std::string text;  // concatenated, whitespace-trimmed character data
  std::vector<Element> children;

  Element() = default;
  explicit Element(std::string element_name) : name(std::move(element_name)) {}

  const std::string* attribute(std::string_view key) const;
  const Element* child(std::string_view child_name) const;

  // Adds a child and returns a reference to it (valid until the next add).
  Element& addChild(std::string child_name);
  // Sets (or replaces) an attribute; returns *this for chaining.
  Element& setAttribute(std::string key, std::string value);
  Element& setText(std::string value);

  // Looks up a value relative to this element using the EKI XPath subset:
  //   "Pos/@X"   -> attribute X of child <Pos>
  //   "Id"       -> text of child <Id>
  //   "@Seq"     -> attribute Seq of this element
  // The root name itself is NOT part of the path.
  std::optional<std::string> value(std::string_view path) const;
};

// Parses a single XML document. Throws ParseError on malformed input.
Element parse(std::string_view document);

// Serializes compactly, without an XML declaration (EKI does not need one).
std::string serialize(const Element& element);

// Escapes &, <, >, " and ' for use in text or attribute values.
std::string escape(std::string_view raw);

// Splits a byte stream into complete top-level XML elements.
//
//   framer.feed(buf, n);
//   while (auto doc = framer.next()) { auto e = xml::parse(*doc); ... }
//
// Bytes outside of elements (whitespace, CR/LF, XML declarations, comments)
// are discarded. If the internal buffer grows beyond max_buffer_bytes
// without producing a complete element, overflowed() becomes true and the
// buffer is cleared - the caller should treat this as a protocol error.
class StreamFramer {
 public:
  explicit StreamFramer(std::size_t max_buffer_bytes = 1 << 20);

  void feed(const char* data, std::size_t size);
  void feed(std::string_view data) { feed(data.data(), data.size()); }

  std::optional<std::string> next();

  void reset();
  bool overflowed() const { return overflowed_; }
  std::size_t buffered() const { return buffer_.size(); }

 private:
  std::string buffer_;
  std::size_t max_buffer_bytes_;
  bool overflowed_ = false;
};

}  // namespace kuka_bridge::xml
