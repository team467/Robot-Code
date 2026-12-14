package tools;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

final class StudioJson {
  private final String text;
  private int position = 0;

  private StudioJson(String text) {
    this.text = text;
  }

  static Object parse(String text) {
    StudioJson parser = new StudioJson(text);
    Object value = parser.value();
    parser.skipSpace();
    if (parser.position != text.length()) {
      throw new IllegalArgumentException("Unexpected text after the request");
    }
    return value;
  }

  @SuppressWarnings("unchecked")
  static Map<String, Object> object(Object value) {
    if (value instanceof Map<?, ?> map) {
      return (Map<String, Object>) map;
    }
    throw new IllegalArgumentException("The request is missing a section");
  }

  @SuppressWarnings("unchecked")
  static List<Object> list(Object value) {
    if (value instanceof List<?> list) {
      return (List<Object>) list;
    }
    throw new IllegalArgumentException("The request is missing a list");
  }

  static String string(Object value) {
    if (value instanceof String || value instanceof Boolean) {
      return value.toString();
    }
    if (value instanceof Double number) {
      return number == Math.rint(number) && Math.abs(number) < 1e15
          ? Long.toString(number.longValue())
          : number.toString();
    }
    throw new IllegalArgumentException("The request is missing a value");
  }

  static String write(Object value) {
    StringBuilder out = new StringBuilder();
    write(out, value);
    return out.toString();
  }

  private static void write(StringBuilder out, Object value) {
    if (value instanceof Map<?, ?> map) {
      out.append('{');
      boolean first = true;
      for (Map.Entry<?, ?> entry : map.entrySet()) {
        out.append(first ? "" : ",");
        first = false;
        quote(out, entry.getKey().toString());
        out.append(':');
        write(out, entry.getValue());
      }
      out.append('}');
    } else if (value instanceof List<?> list) {
      out.append('[');
      for (int i = 0; i < list.size(); i++) {
        out.append(i == 0 ? "" : ",");
        write(out, list.get(i));
      }
      out.append(']');
    } else if (value instanceof Number || value instanceof Boolean) {
      out.append(value);
    } else if (value == null) {
      out.append("null");
    } else {
      quote(out, value.toString());
    }
  }

  private static void quote(StringBuilder out, String text) {
    out.append('"');
    for (char c : text.toCharArray()) {
      switch (c) {
        case '"' -> out.append("\\\"");
        case '\\' -> out.append("\\\\");
        case '\n' -> out.append("\\n");
        case '\r' -> out.append("\\r");
        case '\t' -> out.append("\\t");
        default -> {
          if (c < 0x20 || c == '<' || c == '>') {
            out.append(String.format("\\u%04x", (int) c));
          } else {
            out.append(c);
          }
        }
      }
    }
    out.append('"');
  }

  private void skipSpace() {
    while (position < text.length() && Character.isWhitespace(text.charAt(position))) {
      position++;
    }
  }

  private char next() {
    if (position >= text.length()) {
      throw new IllegalArgumentException("The request ended early");
    }
    return text.charAt(position);
  }

  private void expect(char wanted) {
    skipSpace();
    if (next() != wanted) {
      throw new IllegalArgumentException("Expected " + wanted + " at character " + position);
    }
    position++;
  }

  private Object value() {
    skipSpace();
    char c = next();
    if (c == '{') {
      return objectValue();
    }
    if (c == '[') {
      return listValue();
    }
    if (c == '"') {
      return stringValue();
    }
    if (text.startsWith("true", position)) {
      position += 4;
      return Boolean.TRUE;
    }
    if (text.startsWith("false", position)) {
      position += 5;
      return Boolean.FALSE;
    }
    if (text.startsWith("null", position)) {
      position += 4;
      return null;
    }
    int start = position;
    while (position < text.length() && "+-0123456789.eE".indexOf(text.charAt(position)) >= 0) {
      position++;
    }
    try {
      return Double.parseDouble(text.substring(start, position));
    } catch (NumberFormatException e) {
      throw new IllegalArgumentException("Unexpected text at character " + start);
    }
  }

  private Map<String, Object> objectValue() {
    Map<String, Object> result = new LinkedHashMap<>();
    expect('{');
    skipSpace();
    if (next() == '}') {
      position++;
      return result;
    }
    while (true) {
      skipSpace();
      String key = stringValue();
      expect(':');
      result.put(key, value());
      skipSpace();
      if (next() == ',') {
        position++;
      } else {
        expect('}');
        return result;
      }
    }
  }

  private List<Object> listValue() {
    List<Object> result = new ArrayList<>();
    expect('[');
    skipSpace();
    if (next() == ']') {
      position++;
      return result;
    }
    while (true) {
      result.add(value());
      skipSpace();
      if (next() == ',') {
        position++;
      } else {
        expect(']');
        return result;
      }
    }
  }

  private String stringValue() {
    expect('"');
    StringBuilder result = new StringBuilder();
    while (true) {
      char c = next();
      position++;
      if (c == '"') {
        return result.toString();
      }
      if (c != '\\') {
        result.append(c);
        continue;
      }
      char escaped = next();
      position++;
      switch (escaped) {
        case 'n' -> result.append('\n');
        case 't' -> result.append('\t');
        case 'r' -> result.append('\r');
        case 'b' -> result.append('\b');
        case 'f' -> result.append('\f');
        case 'u' -> {
          if (position + 4 > text.length()) {
            throw new IllegalArgumentException("The request ended early");
          }
          result.append((char) Integer.parseInt(text.substring(position, position + 4), 16));
          position += 4;
        }
        default -> result.append(escaped);
      }
    }
  }
}
