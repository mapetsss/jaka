#ifndef JAKA_DRIVER_SDK_DIAGNOSTIC_HPP_
#define JAKA_DRIVER_SDK_DIAGNOSTIC_HPP_

#include "jaka_driver/jkerr.h"
#include "rclcpp/rclcpp.hpp"

namespace jaka_driver
{
struct OfficialSdkError {const char * symbol; const char * meaning;};
inline OfficialSdkError official_sdk_error(int code)
{
  if (code > 10000) {
    switch (code - 10000) {
      case 0: return {"GRPC_OK", "Not an error; returned on success."};
      case 1: return {"GRPC_CANCELLED", "The operation was cancelled (typically by the caller)."};
      case 2: return {"GRPC_UNKNOWN", "Unknown error. An example of where this error may be returned is if a Status value received from another address space belongs to an error-space that is not known in this address space. Also errors raised by APIs that do not return enough error information may be converted to this error."};
      case 3: return {"GRPC_INVALID_ARGUMENT", "Client specified an invalid argument. Note that this differs from FAILED_PRECONDITION. INVALID_ARGUMENT indicates arguments that are problematic regardless of the state of the system (e.g., a malformed file name)."};
      case 4: return {"GRPC_DEADLINE_EXCEEDED", "Deadline expired before operation could complete. For operations that change the state of the system, this error may be returned even if the operation has completed successfully. For example, a successful response from a server could have been delayed long enough for the deadline to expire."};
      case 5: return {"GRPC_NOT_FOUND", "Some requested entity (e.g., file or directory) was not found."};
      case 6: return {"GRPC_ALREADY_EXISTS", "Some entity that we attempted to create (e.g., file or directory) already exists."};
      case 7: return {"GRPC_PERMISSION_DENIED", "The caller does not have permission to execute the specified operation. PERMISSION_DENIED must not be used for rejections caused by exhausting some resource (use RESOURCE_EXHAUSTED instead for those errors). PERMISSION_DENIED must not be used if the caller can not be identified (use UNAUTHENTICATED instead for those errors)."};
      case 16: return {"GRPC_UNAUTHENTICATED", "The request does not have valid authentication credentials for the operation."};
      case 8: return {"GRPC_RESOURCE_EXHAUSTED", "Some resource has been exhausted, perhaps a per-user quota, or perhaps the entire file system is out of space."};
      case 9: return {"GRPC_FAILED_PRECONDITION", "Operation was rejected because the system is not in a state required for the operation's execution. For example, directory to be deleted may be non-empty, an rmdir operation is applied to a non-directory, etc. //   /// A litmus test that may help a service implementor in deciding between FAILED_PRECONDITION, ABORTED, and UNAVAILABLE:  (a) Use UNAVAILABLE if the client can retry just the failing call.  (b) Use ABORTED if the client should retry at a higher-level      (e.g., restarting a read-modify-write sequence).  (c) Use FAILED_PRECONDITION if the client should not retry until      the system state has been explicitly fixed. E.g., if an \"rmdir\"      fails because the directory is non-empty, FAILED_PRECONDITION      should be returned since the client should not retry unless      they have first fixed up the directory by deleting files from it.  (d) Use FAILED_PRECONDITION if the client performs conditional      REST Get/Update/Delete on a resource and the resource on the      server does not match the condition. E.g., conflicting      read-modify-write on the same resource."};
      case 10: return {"GRPC_ABORTED", "The operation was aborted, typically due to a concurrency issue like sequencer check failures, transaction aborts, etc. //   /// See litmus test above for deciding between FAILED_PRECONDITION, ABORTED, and UNAVAILABLE."};
      case 11: return {"GRPC_OUT_OF_RANGE", "Operation was attempted past the valid range. E.g., seeking or reading past end of file. //   /// Unlike INVALID_ARGUMENT, this error indicates a problem that may be fixed if the system state changes. For example, a 32-bit file system will generate INVALID_ARGUMENT if asked to read at an offset that is not in the range [0,2^32-1], but it will generate OUT_OF_RANGE if asked to read from an offset past the current file size. //   /// There is a fair bit of overlap between FAILED_PRECONDITION and OUT_OF_RANGE. We recommend using OUT_OF_RANGE (the more specific error) when it applies so that callers who are iterating through a space can easily look for an OUT_OF_RANGE error to detect when they are done."};
      case 12: return {"GRPC_UNIMPLEMENTED", "Operation is not implemented or not supported/enabled in this service."};
      case 13: return {"GRPC_INTERNAL", "Internal errors. Means some invariants expected by underlying System has been broken. If you see one of these errors, Something is very broken."};
      case 14: return {"GRPC_UNAVAILABLE", "The service is currently unavailable. This is a most likely a transient condition and may be corrected by retrying with a backoff. Note that it is not always safe to retry non-idempotent operations. //   /// \\warning Although data MIGHT not have been transmitted when this status occurs, there is NOT A GUARANTEE that the server has not seen anything. So in general it is unsafe to retry on this status code if the call is non-idempotent. //   /// See litmus test above for deciding between FAILED_PRECONDITION, ABORTED, and UNAVAILABLE."};
      case 15: return {"GRPC_DATA_LOSS", "Unrecoverable data loss or corruption."};
      default: break;
    }
  }
  switch (code) {
    case ERR_SUCC: return {"ERR_SUCC", "success"};
    case ERR_FUCTION_CALL_ERROR: return {"ERR_FUCTION_CALL_ERROR", "interface error or controller not support"};
    case ERR_INVALID_HANDLER: return {"ERR_INVALID_HANDLER", "invalid handler"};
    case ERR_INVALID_PARAMETER: return {"ERR_INVALID_PARAMETER", "invalid parameter"};
    case ERR_COMMUNICATION_ERR: return {"ERR_COMMUNICATION_ERR", "fail to connect"};
    case ERR_KINE_INVERSE_ERR: return {"ERR_KINE_INVERSE_ERR", "kine_inverse error"};
    case ERR_EMERGENCY_PRESSED: return {"ERR_EMERGENCY_PRESSED", "e-stop"};
    case ERR_NOT_POWERED: return {"ERR_NOT_POWERED", "not power on"};
    case ERR_NOT_ENABLED: return {"ERR_NOT_ENABLED", "not enable"};
    case ERR_DISABLE_SERVOMODE: return {"ERR_DISABLE_SERVOMODE", "not in servo mode"};
    case ERR_NOT_OFF_ENABLE: return {"ERR_NOT_OFF_ENABLE", "must turn off enable first"};
    case ERR_PROGRAM_IS_RUNNING: return {"ERR_PROGRAM_IS_RUNNING", "cannot operate, program is running"};
    case ERR_CANNOT_OPEN_FILE: return {"ERR_CANNOT_OPEN_FILE", "cannot open file, or file doesn't exist"};
    case ERR_MOTION_ABNORMAL: return {"ERR_MOTION_ABNORMAL", "motion abnormal"};
    case ERR_FTP_PERFORM: return {"ERR_FTP_PERFORM", "ftp error"};
    case ERR_VALUE_OVERSIZE: return {"ERR_VALUE_OVERSIZE", "socket msg or value oversize"};
    case ERR_KINE_FORWARD: return {"ERR_KINE_FORWARD", "kine_forward error"};
    case ERR_EMPTY_FOLDER: return {"ERR_EMPTY_FOLDER", "not support empty folder"};
    case ERR_INVALID_DH: return {"ERR_INVALID_DH", "wrong DH"};
    case ERR_INVALID_ADMIT_CTRL_CONFIG: return {"ERR_INVALID_ADMIT_CTRL_CONFIG", "official definition has no description"};
    case ERR_PROTECTIVE_STOP: return {"ERR_PROTECTIVE_STOP", "protective stop"};
    case ERR_EMERGENCY_STOP: return {"ERR_EMERGENCY_STOP", "emergency stop"};
    case ERR_SOFT_LIMIT: return {"ERR_SOFT_LIMIT", "on soft limit"};
    case ERR_CMD_ENCODE: return {"ERR_CMD_ENCODE", "fail to encode cmd string"};
    case ERR_CMD_DECODE: return {"ERR_CMD_DECODE", "fail to decode cmd string"};
    case ERR_UNCOMPRESS: return {"ERR_UNCOMPRESS", "fail to uncompress port 10004 string"};
    case ERR_MOVEL: return {"ERR_MOVEL", "move linear error"};
    case ERR_MOVEJ: return {"ERR_MOVEJ", "move joint error"};
    case ERR_MOVEC: return {"ERR_MOVEC", "move circular error"};
    case ERR_MOTION_TIMEOUT: return {"ERR_MOTION_TIMEOUT", "block_wait timeout"};
    case ERR_POWERON_TIMEOUT: return {"ERR_POWERON_TIMEOUT", "power on timeout"};
    case ERR_POWEROFF_TIMEOUT: return {"ERR_POWEROFF_TIMEOUT", "power off timeout"};
    case ERR_ENABLE_TIMEOUT: return {"ERR_ENABLE_TIMEOUT", "enable timeout"};
    case ERR_DISABLE_TIMEOUT: return {"ERR_DISABLE_TIMEOUT", "disable robot timeout"};
    case ERR_USERFRAME_SET_TIMEOUT: return {"ERR_USERFRAME_SET_TIMEOUT", "fail to set userframe"};
    case ERR_TOOL_SET_TIMEOUT: return {"ERR_TOOL_SET_TIMEOUT", "fail to set tool"};
#ifdef ERR_EDG_INIT
    case ERR_EDG_INIT: return {"ERR_EDG_INIT", "EDG initialization failed."};
    case ERR_EDG_RUNNING: return {"ERR_EDG_RUNNING", "EDG is running; only EDG interface may be used."};
    case ERR_EDG_MODE: return {"ERR_EDG_MODE", "EDG mode does not support servo submission."};
    case ERR_SERVO_FULL: return {"ERR_SERVO_FULL", "Servo queue is full."};
    case ERR_SERVO_NOT_RUN: return {"ERR_SERVO_NOT_RUN", "Servo is not running."};
#endif
    case ERR_IO_SET_TIMEOUT: return {"ERR_IO_SET_TIMEOUT", "fail to set IO"};
    case ERR_OPERATION_TIMEOUT: return {"ERR_OPERATION_TIMEOUT", "operation timeout"};
    case ERR_NO_IMPLEMENT: return {"ERR_NO_IMPLEMENT", "not implement"};
    case ERR_DEPRECATE: return {"ERR_DEPRECATE", "deprecated interface, will be removed in the future, function is still available"};
    case ERR_OBSOLETE: return {"ERR_OBSOLETE", "obsolete interface, will be removed in the future, function is unavailable"};
    default: return {"UNMAPPED", "official explanation not available; raw code retained"};
  }
}
inline int record_sdk_call(const rclcpp::Logger & logger, const char * operation,
  int code, const char * file, int line, const char * request)
{
  if (code != 0) {
    const auto info = official_sdk_error(code);
    RCLCPP_ERROR(logger,
      "JAKA_SDK_FAILURE request=%s operation=%s sdk_code=%d official_symbol=%s official_meaning=%s source=%s:%d",
      request, operation, code, info.symbol, info.meaning, file, line);
  }
  return code;
}
inline void record_controller_error(const rclcpp::Logger & logger, int code,
  const char * file, int line, const char * request)
{
  if (code != 0) RCLCPP_ERROR(logger,
    "JAKA_CONTROLLER_FAILURE request=%s controller_code=%d official_meaning=unverified_for_current_firmware source=%s:%d",
    request, code, file, line);
}
}  // namespace jaka_driver

#define JAKA_SDK_CALL(logger, request, expression) \
  ::jaka_driver::record_sdk_call(logger, #expression, (expression), __FILE__, __LINE__, request)
#define JAKA_CONTROLLER_ERROR(logger, request, code) \
  ::jaka_driver::record_controller_error(logger, code, __FILE__, __LINE__, request)
#endif
