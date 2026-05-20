// Status / Expected / ErrorCode behavior.

#include "check_macros.hpp"

#include "mscal/core/error_codes.hpp"
#include "mscal/core/expected.hpp"
#include "mscal/core/status.hpp"

#include <string>

using namespace mscal;

namespace {

Expected<int> divide(int a, int b) {
  if (b == 0) return Status::fail(ErrorCode::InvalidArgument, "divide by zero");
  return a / b;
}

}  // namespace

int main() {
  // Status default-constructs as Ok.
  Status s;
  MSCAL_CHECK(s.ok());
  MSCAL_CHECK_EQ(s.code(), ErrorCode::Ok);
  MSCAL_CHECK(static_cast<bool>(s));

  // Failure carries code and message.
  Status f = Status::fail(ErrorCode::ImageNotFound, "missing file");
  MSCAL_CHECK(!f.ok());
  MSCAL_CHECK(f.is_error());
  MSCAL_CHECK_EQ(f.code(), ErrorCode::ImageNotFound);
  MSCAL_CHECK(f.message() == std::string{"missing file"});

  // Expected: value path.
  Expected<int> ok = divide(10, 2);
  MSCAL_CHECK(ok.ok());
  MSCAL_CHECK_EQ(ok.value(), 5);
  MSCAL_CHECK_EQ(ok.value_or(-1), 5);
  MSCAL_CHECK_EQ(ok.code(), ErrorCode::Ok);

  // Expected: error path.
  Expected<int> err = divide(1, 0);
  MSCAL_CHECK(!err.ok());
  MSCAL_CHECK_EQ(err.code(), ErrorCode::InvalidArgument);
  MSCAL_CHECK_EQ(err.value_or(-7), -7);
  MSCAL_CHECK(err.error().message() == std::string{"divide by zero"});

  // ErrorCode name table covers every enumerator we use here.
  MSCAL_CHECK(error_code_name(ErrorCode::Ok) == std::string{"Ok"});
  MSCAL_CHECK(error_code_name(ErrorCode::AprilgridDetectorUnavailable)
              == std::string{"AprilgridDetectorUnavailable"});

  MSCAL_TEST_REPORT("core_status");
}
