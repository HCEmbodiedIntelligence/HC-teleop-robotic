#include <pybind11/pybind11.h>

#include <cstdint>
#include <cstring>
#include <stdexcept>
#include <string>
#include <vector>

namespace py = pybind11;

namespace {

inline uint32_t read_u32(const uint8_t* p, bool little_endian) {
  uint32_t v;
  std::memcpy(&v, p, 4);
#if __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__
  if (!little_endian) v = __builtin_bswap32(v);
#else
  if (little_endian) v = __builtin_bswap32(v);
#endif
  return v;
}

inline void write_u32(uint8_t* p, uint32_t v, bool little_endian) {
#if __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__
  if (!little_endian) v = __builtin_bswap32(v);
#else
  if (little_endian) v = __builtin_bswap32(v);
#endif
  std::memcpy(p, &v, 4);
}

inline double read_f64(const uint8_t* p, bool little_endian) {
  uint64_t bits;
  std::memcpy(&bits, p, 8);
#if __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__
  if (!little_endian) bits = __builtin_bswap64(bits);
#else
  if (little_endian) bits = __builtin_bswap64(bits);
#endif
  double d;
  std::memcpy(&d, &bits, 8);
  return d;
}

inline void write_f64(uint8_t* p, double d, bool little_endian) {
  uint64_t bits;
  std::memcpy(&bits, &d, 8);
#if __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__
  if (!little_endian) bits = __builtin_bswap64(bits);
#else
  if (little_endian) bits = __builtin_bswap64(bits);
#endif
  std::memcpy(p, &bits, 8);
}

// Strict RFC 3629 UTF-8 validator so no-GIL CDR parsing mirrors PyUnicode_DecodeUTF8.
bool is_valid_utf8(const uint8_t* s, std::size_t len) {
  std::size_t i = 0;
  while (i < len) {
    const uint8_t b0 = s[i];
    if (b0 <= 0x7F) {
      ++i;
      continue;
    }
    if (b0 >= 0xC2 && b0 <= 0xDF) {
      if (i + 1 >= len) return false;
      const uint8_t b1 = s[i + 1];
      if ((b1 & 0xC0) != 0x80) return false;
      i += 2;
      continue;
    }
    if (b0 >= 0xE0 && b0 <= 0xEF) {
      if (i + 2 >= len) return false;
      const uint8_t b1 = s[i + 1];
      const uint8_t b2 = s[i + 2];
      if ((b1 & 0xC0) != 0x80 || (b2 & 0xC0) != 0x80) return false;
      if (b0 == 0xE0 && b1 < 0xA0) return false;  // overlong
      if (b0 == 0xED && b1 > 0x9F) return false;  // UTF-16 surrogate
      i += 3;
      continue;
    }
    if (b0 >= 0xF0 && b0 <= 0xF4) {
      if (i + 3 >= len) return false;
      const uint8_t b1 = s[i + 1];
      const uint8_t b2 = s[i + 2];
      const uint8_t b3 = s[i + 3];
      if ((b1 & 0xC0) != 0x80 || (b2 & 0xC0) != 0x80 || (b3 & 0xC0) != 0x80) {
        return false;
      }
      if (b0 == 0xF0 && b1 < 0x90) return false;  // overlong
      if (b0 == 0xF4 && b1 > 0x8F) return false;  // > U+10FFFF
      i += 4;
      continue;
    }
    return false;
  }
  return true;
}

std::vector<uint8_t> copy_cdr_bytes(const py::handle& obj) {
  if (!PyBytes_Check(obj.ptr())) {
    throw std::invalid_argument("unsupported CDR representation");
  }
  char* buf = nullptr;
  Py_ssize_t len = 0;
  if (PyBytes_AsStringAndSize(obj.ptr(), &buf, &len) != 0) {
    throw py::error_already_set();
  }
  const auto* ubuf = reinterpret_cast<const uint8_t*>(buf);
  const auto ulen = static_cast<std::size_t>(len);
  if (ulen < 4 || ubuf[0] != 0 || (ubuf[1] != 0 && ubuf[1] != 1)) {
    throw std::invalid_argument("unsupported CDR representation");
  }
  return std::vector<uint8_t>(ubuf, ubuf + ulen);
}

class CdrCursor {
 public:
  CdrCursor(const uint8_t* data, std::size_t size)
      : data_(data), size_(size), offset_(4), little_endian_(data[1] != 0) {}

  std::size_t offset() const { return offset_; }
  void set_offset(std::size_t off) { offset_ = off; }

  void align(std::size_t alignment) {
    const std::size_t rem = (offset_ - 4) % alignment;
    if (rem != 0) {
      offset_ += alignment - rem;
    }
  }

  uint32_t read_uint() {
    align(4);
    if (offset_ + 4 > size_) {
      throw std::invalid_argument("truncated CDR length");
    }
    const uint32_t val = read_u32(data_ + offset_, little_endian_);
    offset_ += 4;
    return val;
  }

  std::string read_utf8_string() {
    const uint32_t count = read_uint();
    const std::size_t end = offset_ + static_cast<std::size_t>(count);
    if (count == 0 || end > size_ || data_[end - 1] != 0) {
      throw std::invalid_argument("invalid CDR string");
    }
    if (!is_valid_utf8(data_ + offset_, static_cast<std::size_t>(count - 1))) {
      throw std::invalid_argument("invalid UTF-8 in CDR string");
    }
    std::string out(reinterpret_cast<const char*>(data_ + offset_),
                    static_cast<std::size_t>(count - 1));
    offset_ = end;
    return out;
  }

  void skip_string() {
    const uint32_t count = read_uint();
    const std::size_t end = offset_ + static_cast<std::size_t>(count);
    if (count == 0 || end > size_ || data_[end - 1] != 0) {
      throw std::invalid_argument("invalid CDR string");
    }
    if (!is_valid_utf8(data_ + offset_, static_cast<std::size_t>(count - 1))) {
      throw std::invalid_argument("invalid UTF-8 in CDR string");
    }
    offset_ = end;
  }

  std::vector<double> read_doubles(uint32_t& out_count) {
    const uint32_t count = read_uint();
    out_count = count;
    if (count > 0) {
      align(8);
    }
    const std::size_t bytes_needed = static_cast<std::size_t>(count) * 8;
    if (bytes_needed > size_ - offset_) {
      throw std::invalid_argument("truncated CDR double sequence");
    }
    std::vector<double> out(count);
    for (uint32_t i = 0; i < count; ++i) {
      out[i] = read_f64(data_ + offset_ + static_cast<std::size_t>(i) * 8,
                        little_endian_);
    }
    offset_ += bytes_needed;
    return out;
  }

  uint32_t skip_doubles() {
    const uint32_t count = read_uint();
    if (count > 0) {
      align(8);
    }
    const std::size_t bytes_needed = static_cast<std::size_t>(count) * 8;
    if (bytes_needed > size_ - offset_) {
      throw std::invalid_argument("truncated CDR double sequence");
    }
    offset_ += bytes_needed;
    return count;
  }

 private:
  const uint8_t* data_;
  std::size_t size_;
  std::size_t offset_;
  bool little_endian_;
};

py::str make_py_str(const std::string& s) {
  PyObject* py_s = PyUnicode_DecodeUTF8(
      s.data(), static_cast<Py_ssize_t>(s.size()), nullptr);
  if (py_s == nullptr) {
    throw py::error_already_set();
  }
  return py::reinterpret_steal<py::str>(py_s);
}

py::str read_string_py(py::object raw) {
  std::vector<uint8_t> raw_buf = copy_cdr_bytes(raw);
  std::string out;
  {
    py::gil_scoped_release release;
    CdrCursor cursor(raw_buf.data(), raw_buf.size());
    out = cursor.read_utf8_string();
  }
  return make_py_str(out);
}

py::bytes write_string_py(py::str value) {
  Py_ssize_t utf8_len = 0;
  const char* utf8 = PyUnicode_AsUTF8AndSize(value.ptr(), &utf8_len);
  if (utf8 == nullptr) {
    throw py::error_already_set();
  }
  std::string utf8_copy(utf8, static_cast<std::size_t>(utf8_len));
  std::string out;
  {
    py::gil_scoped_release release;
    const uint32_t count = static_cast<uint32_t>(utf8_copy.size() + 1);
    out.assign(8 + count, '\0');
    auto* dst = reinterpret_cast<uint8_t*>(out.data());
    dst[0] = 0x00;
    dst[1] = 0x01;
    dst[2] = 0x00;
    dst[3] = 0x00;
    write_u32(dst + 4, count, true);
    if (!utf8_copy.empty()) {
      std::memcpy(dst + 8, utf8_copy.data(), utf8_copy.size());
    }
    dst[8 + utf8_copy.size()] = 0;
  }
  return py::bytes(out);
}

py::tuple parse_joint_state_py(py::object raw) {
  std::vector<uint8_t> raw_buf = copy_cdr_bytes(raw);
  if (raw_buf.size() < 12) {
    throw std::invalid_argument("truncated CDR Header");
  }

  std::size_t prefix_len = 0;
  std::vector<std::string> names_vec;
  std::vector<double> pos_vec;
  std::size_t end_offset = 0;
  {
    py::gil_scoped_release release;
    CdrCursor cursor(raw_buf.data(), raw_buf.size());
    cursor.set_offset(12);
    cursor.skip_string();
    prefix_len = cursor.offset();

    const uint32_t count = cursor.read_uint();
    if (count > (raw_buf.size() - cursor.offset()) / 5) {
      throw std::invalid_argument("impossible CDR joint count");
    }
    names_vec.reserve(count);
    for (uint32_t i = 0; i < count; ++i) {
      names_vec.push_back(cursor.read_utf8_string());
    }
    uint32_t pos_count = 0;
    pos_vec = cursor.read_doubles(pos_count);
    const uint32_t vel_count = cursor.skip_doubles();
    const uint32_t eff_count = cursor.skip_doubles();

    const std::size_t padding_budget =
        4 * (static_cast<std::size_t>(pos_count == 0) +
             static_cast<std::size_t>(vel_count == 0) +
             static_cast<std::size_t>(eff_count == 0));
    if (cursor.offset() > raw_buf.size() ||
        raw_buf.size() - cursor.offset() > padding_budget) {
      throw std::invalid_argument("unexpected trailing JointState data");
    }
    end_offset = cursor.offset();
  }

  py::tuple names(names_vec.size());
  for (std::size_t i = 0; i < names_vec.size(); ++i) {
    names[i] = make_py_str(names_vec[i]);
  }
  py::tuple positions(pos_vec.size());
  for (std::size_t i = 0; i < pos_vec.size(); ++i) {
    positions[i] = py::float_(pos_vec[i]);
  }
  py::bytes prefix(reinterpret_cast<const char*>(raw_buf.data()), prefix_len);
  return py::make_tuple(names, positions, prefix, end_offset);
}

py::bytes trim_joint_state_cdr_py(py::object raw) {
  std::vector<uint8_t> raw_buf = copy_cdr_bytes(raw);
  if (raw_buf.size() < 12) {
    throw std::invalid_argument("truncated CDR Header");
  }

  std::size_t trimmed_end = 0;
  {
    py::gil_scoped_release release;
    CdrCursor cursor(raw_buf.data(), raw_buf.size());
    cursor.set_offset(12);
    cursor.skip_string();

    const uint32_t count = cursor.read_uint();
    if (count > (raw_buf.size() - cursor.offset()) / 5) {
      throw std::invalid_argument("impossible CDR joint count");
    }
    for (uint32_t i = 0; i < count; ++i) {
      cursor.skip_string();
    }
    const uint32_t pos_count = cursor.skip_doubles();
    const uint32_t vel_count = cursor.skip_doubles();
    const uint32_t eff_count = cursor.skip_doubles();

    const std::size_t padding_budget =
        4 * (static_cast<std::size_t>(pos_count == 0) +
             static_cast<std::size_t>(vel_count == 0) +
             static_cast<std::size_t>(eff_count == 0));
    if (cursor.offset() > raw_buf.size() ||
        raw_buf.size() - cursor.offset() > padding_budget) {
      throw std::invalid_argument("unexpected trailing JointState data");
    }
    trimmed_end = cursor.offset();
  }

  if (trimmed_end == raw_buf.size()) {
    return py::reinterpret_borrow<py::bytes>(raw);
  }
  return py::bytes(reinterpret_cast<const char*>(raw_buf.data()), trimmed_end);
}

void extract_doubles(const py::handle& obj, std::vector<double>& out) {
  out.clear();
  PyObject* ptr = obj.ptr();
  if (PyObject_CheckBuffer(ptr)) {
    Py_buffer view;
    if (PyObject_GetBuffer(ptr, &view, PyBUF_FORMAT | PyBUF_CONTIG_RO) == 0) {
      if (view.ndim == 1 && view.format != nullptr && view.format[0] == 'd' &&
          view.format[1] == '\0' && view.itemsize == sizeof(double) &&
          (view.strides == nullptr || view.strides[0] == sizeof(double))) {
        const std::size_t n = static_cast<std::size_t>(view.len) / sizeof(double);
        out.resize(n);
        if (n > 0) {
          std::memcpy(out.data(), view.buf, n * sizeof(double));
        }
        PyBuffer_Release(&view);
        return;
      }
      PyBuffer_Release(&view);
    } else {
      PyErr_Clear();
    }
  }
  if (PyList_CheckExact(ptr)) {
    const Py_ssize_t n = PyList_GET_SIZE(ptr);
    out.resize(static_cast<std::size_t>(n));
    for (Py_ssize_t i = 0; i < n; ++i) {
      const double v = PyFloat_AsDouble(PyList_GET_ITEM(ptr, i));
      if (v == -1.0 && PyErr_Occurred()) {
        throw py::error_already_set();
      }
      out[static_cast<std::size_t>(i)] = v;
    }
    return;
  }
  if (PyTuple_CheckExact(ptr)) {
    const Py_ssize_t n = PyTuple_GET_SIZE(ptr);
    out.resize(static_cast<std::size_t>(n));
    for (Py_ssize_t i = 0; i < n; ++i) {
      const double v = PyFloat_AsDouble(PyTuple_GET_ITEM(ptr, i));
      if (v == -1.0 && PyErr_Occurred()) {
        throw py::error_already_set();
      }
      out[static_cast<std::size_t>(i)] = v;
    }
    return;
  }
  py::sequence seq = py::reinterpret_borrow<py::sequence>(obj);
  const std::size_t n = static_cast<std::size_t>(py::len(seq));
  out.resize(n);
  for (std::size_t i = 0; i < n; ++i) {
    out[i] = seq[i].cast<double>();
  }
}

std::vector<std::string> extract_utf8_strings(py::sequence seq) {
  const std::size_t n = static_cast<std::size_t>(py::len(seq));
  std::vector<std::string> out;
  out.reserve(n);
  for (std::size_t i = 0; i < n; ++i) {
    py::str s = seq[i].cast<py::str>();
    Py_ssize_t slen = 0;
    const char* ptr = PyUnicode_AsUTF8AndSize(s.ptr(), &slen);
    if (ptr == nullptr) {
      throw py::error_already_set();
    }
    out.emplace_back(ptr, static_cast<std::size_t>(slen));
  }
  return out;
}

inline std::size_t align_up(std::size_t len, std::size_t alignment) {
  const std::size_t rem = (len - 4) % alignment;
  return rem == 0 ? len : len + (alignment - rem);
}

py::bytes position_label_py(py::object header_prefix,
                            py::sequence names,
                            py::sequence positions) {
  std::vector<uint8_t> prefix_buf = copy_cdr_bytes(header_prefix);
  std::vector<std::string> name_strs = extract_utf8_strings(names);
  std::vector<double> pos_vec;
  extract_doubles(positions, pos_vec);
  if (name_strs.size() != pos_vec.size()) {
    throw std::invalid_argument("joint names/positions length mismatch");
  }

  std::string out;
  {
    py::gil_scoped_release release;
    const std::size_t n = name_strs.size();
    const bool little_endian = (prefix_buf[1] != 0);

    std::size_t total_size = align_up(prefix_buf.size(), 4) + 4;
    for (const auto& s : name_strs) {
      total_size = align_up(total_size, 4) + 4 + s.size() + 1;
    }
    total_size = align_up(total_size, 4) + 4;
    if (n > 0) {
      total_size = align_up(total_size, 8) + n * 8;
    }
    total_size = align_up(total_size, 4) + 4;
    total_size = align_up(total_size, 4) + 4;

    out.assign(total_size, '\0');
    auto* dst = reinterpret_cast<uint8_t*>(out.data());
    std::memcpy(dst, prefix_buf.data(), prefix_buf.size());
    std::size_t pos = align_up(prefix_buf.size(), 4);

    write_u32(dst + pos, static_cast<uint32_t>(n), little_endian);
    pos += 4;
    for (const auto& s : name_strs) {
      pos = align_up(pos, 4);
      write_u32(dst + pos, static_cast<uint32_t>(s.size() + 1), little_endian);
      pos += 4;
      if (!s.empty()) {
        std::memcpy(dst + pos, s.data(), s.size());
        pos += s.size();
      }
      dst[pos++] = 0;
    }

    pos = align_up(pos, 4);
    write_u32(dst + pos, static_cast<uint32_t>(n), little_endian);
    pos += 4;
    if (n > 0) {
      pos = align_up(pos, 8);
      for (double v : pos_vec) {
        write_f64(dst + pos, v, little_endian);
        pos += 8;
      }
    }
    pos = align_up(pos, 4);
    write_u32(dst + pos, 0U, little_endian);
    pos += 4;
    pos = align_up(pos, 4);
    write_u32(dst + pos, 0U, little_endian);
  }
  return py::bytes(out);
}

py::bytes serialize_joint_state_py(int64_t sec,
                                   int64_t nanosec,
                                   py::str frame_id,
                                   py::sequence names,
                                   py::object positions,
                                   py::object velocities,
                                   py::object efforts) {
  if (sec < INT32_MIN || sec > INT32_MAX) {
    throw std::invalid_argument("JointState header.stamp.sec out of int32 range");
  }
  if (nanosec < 0 || nanosec > UINT32_MAX) {
    throw std::invalid_argument("JointState header.stamp.nanosec out of uint32 range");
  }

  Py_ssize_t fid_len = 0;
  const char* fid_utf8 = PyUnicode_AsUTF8AndSize(frame_id.ptr(), &fid_len);
  if (fid_utf8 == nullptr) {
    throw py::error_already_set();
  }
  std::string fid_str(fid_utf8, static_cast<std::size_t>(fid_len));
  std::vector<std::string> name_strs = extract_utf8_strings(names);
  std::vector<double> pos_vec, vel_vec, eff_vec;
  extract_doubles(positions, pos_vec);
  extract_doubles(velocities, vel_vec);
  extract_doubles(efforts, eff_vec);

  std::string out;
  {
    py::gil_scoped_release release;
    const std::size_t n_names = name_strs.size();
    std::size_t total = 12;
    total += 4 + fid_str.size() + 1;
    total = align_up(total, 4) + 4;
    for (const auto& s : name_strs) {
      total = align_up(total, 4) + 4 + s.size() + 1;
    }
    auto add_double_seq = [&](std::size_t count) {
      total = align_up(total, 4) + 4;
      if (count > 0) {
        total = align_up(total, 8) + count * 8;
      }
    };
    add_double_seq(pos_vec.size());
    add_double_seq(vel_vec.size());
    add_double_seq(eff_vec.size());

    out.assign(total, '\0');
    auto* dst = reinterpret_cast<uint8_t*>(out.data());
    dst[0] = 0x00;
    dst[1] = 0x01;
    dst[2] = 0x00;
    dst[3] = 0x00;

    write_u32(dst + 4, static_cast<uint32_t>(static_cast<int32_t>(sec)), true);
    write_u32(dst + 8, static_cast<uint32_t>(nanosec), true);

    std::size_t pos = 12;
    write_u32(dst + pos, static_cast<uint32_t>(fid_str.size() + 1), true);
    pos += 4;
    if (!fid_str.empty()) {
      std::memcpy(dst + pos, fid_str.data(), fid_str.size());
      pos += fid_str.size();
    }
    dst[pos++] = 0;

    pos = align_up(pos, 4);
    write_u32(dst + pos, static_cast<uint32_t>(n_names), true);
    pos += 4;
    for (const auto& s : name_strs) {
      pos = align_up(pos, 4);
      write_u32(dst + pos, static_cast<uint32_t>(s.size() + 1), true);
      pos += 4;
      if (!s.empty()) {
        std::memcpy(dst + pos, s.data(), s.size());
        pos += s.size();
      }
      dst[pos++] = 0;
    }

    auto write_double_seq = [&](const std::vector<double>& vec) {
      pos = align_up(pos, 4);
      write_u32(dst + pos, static_cast<uint32_t>(vec.size()), true);
      pos += 4;
      if (!vec.empty()) {
        pos = align_up(pos, 8);
#if __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__
        std::memcpy(dst + pos, vec.data(), vec.size() * sizeof(double));
        pos += vec.size() * sizeof(double);
#else
        for (double v : vec) {
          write_f64(dst + pos, v, true);
          pos += 8;
        }
#endif
      }
    };
    write_double_seq(pos_vec);
    write_double_seq(vel_vec);
    write_double_seq(eff_vec);
  }
  return py::bytes(out);
}

}  // namespace

PYBIND11_MODULE(_recording_cdr_cpp, m) {
  m.doc() = "C++17 zero-dependency CDR1 codec for HC-teleop recording labels";

  m.def("read_string", &read_string_py, py::arg("raw"));
  m.def("write_string", &write_string_py, py::arg("value"));
  m.def("parse_joint_state", &parse_joint_state_py, py::arg("raw"));
  m.def("trim_joint_state_cdr", &trim_joint_state_cdr_py, py::arg("raw"));
  m.def("position_label", &position_label_py, py::arg("header_prefix"),
        py::arg("names"), py::arg("positions"));
  m.def("serialize_joint_state", &serialize_joint_state_py,
        py::arg("sec"), py::arg("nanosec"), py::arg("frame_id"),
        py::arg("names"), py::arg("positions"),
        py::arg("velocities") = py::tuple(),
        py::arg("efforts") = py::tuple());
}
