#pragma once
#include <stdio.h>

#include <spdlog/spdlog.h>
#include <spdlog/sinks/stdout_color_sinks.h>
#include <spdlog/sinks/basic_file_sink.h>
#include <spdlog/sinks/rotating_file_sink.h>

#include <Eigen/Core>
#include <Eigen/Dense> 
#include <spdlog/fmt/ostr.h>
#include <spdlog/fmt/fmt.h>

#include <sstream>
#include <iostream>
#include <memory>
#include <string>


template <typename Derived>
std::string EigenToString(
    const Eigen::MatrixBase<Derived>& mat)
{
    std::ostringstream oss;
    oss << mat;
    return oss.str();
}
// LOC_INFO("T:\n{}", EigenToString(T));


// 支持输出 Eigen 矩阵
template <typename Scalar, int Rows, int Cols,
          int Options, int MaxRows, int MaxCols>
struct fmt::formatter<
    Eigen::Matrix<Scalar, Rows, Cols, Options, MaxRows, MaxCols>>
    : fmt::formatter<std::string>
{
    template <typename FormatContext>
    auto format(
        const Eigen::Matrix<Scalar, Rows, Cols,
                            Options, MaxRows, MaxCols>& mat,
        FormatContext& ctx) const
    {
        std::ostringstream oss;
        oss << mat;

        return fmt::formatter<std::string>::format(
            oss.str(), ctx);
    }
};


// 支持 Eigen::Transpose 表达式
template <typename Derived>
struct fmt::formatter<Eigen::Transpose<Derived>>
    : fmt::formatter<std::string>
{
    template <typename FormatContext>
    auto format(
        const Eigen::Transpose<Derived>& mat,
        FormatContext& ctx) const
    {
        std::ostringstream oss;
        oss << mat;

        return fmt::formatter<std::string>::format(
            oss.str(), ctx);
    }
};

namespace reloc{
namespace utils{




class Logger {
 public:
  static Logger &instance() {
    static Logger logger;
    return logger;
  }

  int Init(const std::string &tag, const std::string &file_name) {
    if (logger_ != nullptr) {
      return -1;
    }

    // setlocale(LC_ALL, "zh_CN.utf8");

    if (file_name.empty())
    {
        std::cerr << "Log initialization failed: empty file_name"
                  << std::endl;
        return -2;
    }

    try {
      auto max_size = 1048576 * 30;
      auto max_files = 10;
    //   auto console_sink =
    //       std::make_shared<spdlog::sinks::stdout_color_sink_mt>();
    //   console_sink->set_level(spdlog::level::trace);
    //   console_sink->set_pattern("[%L][%Y/%m/%d %T.%e][%t][%s,%!:%#]: %v");

      auto file_sink = std::make_shared<spdlog::sinks::rotating_file_sink_mt>(
          file_name, max_size, max_files);
      file_sink->set_level(spdlog::level::info);
      file_sink->set_pattern("[%L][%Y/%m/%d %T.%e][%t][%s,%!:%#]: %v");

    //   logger_.reset(new spdlog::logger(tag, {console_sink, file_sink}));
      logger_.reset(new spdlog::logger(tag, file_sink));
      logger_->set_level(spdlog::level::info);
      logger_->flush_on(spdlog::level::info);
      spdlog::flush_every(std::chrono::seconds(3));
    } catch (const spdlog::spdlog_ex &ex) {
      std::cerr << "Log initialization failed: " << ex.what() << std::endl;
      return -2;
    }
    return 0;
  }

  std::unique_ptr<spdlog::logger> &logger() { return logger_; }

  Logger(const Logger &) = delete;

  Logger &operator=(const Logger &) = delete;

 private:
  std::unique_ptr<spdlog::logger> logger_ = nullptr;

  Logger() = default;

  ~Logger() = default;
};

}  // namespace utils
}  // namespace reloc

template <class loggerPtr, class... Args>
void loc_log_printf(loggerPtr &logger_ptr, spdlog::level::level_enum level_enum,
                spdlog::source_loc loc, const char *fmt,
                const Args &... args) noexcept {
  if (logger_ptr && logger_ptr->should_log(level_enum)) {
    logger_ptr->log(loc, level_enum, fmt::runtime(fmt), args...);
  }
}

#define LOC_TRACE(fmt, ...)                                             \
  loc_log_printf(reloc::utils::Logger::instance().logger(), spdlog::level::trace,    \
             spdlog::source_loc{__FILE__, __LINE__, SPDLOG_FUNCTION}, fmt, \
             ##__VA_ARGS__)
#define LOC_DEBUG(fmt, ...)                                             \
  loc_log_printf(reloc::utils::Logger::instance().logger(), spdlog::level::debug,    \
             spdlog::source_loc{__FILE__, __LINE__, SPDLOG_FUNCTION}, fmt, \
             ##__VA_ARGS__)
#define LOC_INFO(fmt, ...)                                              \
  loc_log_printf(reloc::utils::Logger::instance().logger(), spdlog::level::info,     \
             spdlog::source_loc{__FILE__, __LINE__, SPDLOG_FUNCTION}, fmt, \
             ##__VA_ARGS__)
#define LOC_WARN(fmt, ...)                                              \
  loc_log_printf(reloc::utils::Logger::instance().logger(), spdlog::level::warn,     \
             spdlog::source_loc{__FILE__, __LINE__, SPDLOG_FUNCTION}, fmt, \
             ##__VA_ARGS__)
#define LOC_ERROR(fmt, ...)                                             \
  loc_log_printf(reloc::utils::Logger::instance().logger(), spdlog::level::err,      \
             spdlog::source_loc{__FILE__, __LINE__, SPDLOG_FUNCTION}, fmt, \
             ##__VA_ARGS__)
#define LOC_CRITICAL(fmt, ...)                                          \
  loc_log_printf(reloc::utils::Logger::instance().logger(), spdlog::level::critical, \
             spdlog::source_loc{__FILE__, __LINE__, SPDLOG_FUNCTION}, fmt, \
             ##__VA_ARGS__)
