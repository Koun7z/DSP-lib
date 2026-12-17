#!/usr/bin/env bash

if [[ -t 1 ]]; then
  C_RESET='\e[0m'
  C_BOLD='\e[1m'
  C_DIM='\e[2m'
  C_UNDER='\e[4m'

  C_RED='\e[31m'
  C_GRN='\e[32m'
  C_YEL='\e[33m'
  C_BLU='\e[34m'
  C_MAG='\e[35m'
  C_CYN='\e[36m'
  C_WHT='\e[37m'
else
  C_RESET= C_BOLD= C_DIM= C_UNDER= C_RED= C_GRN= C_YEL= C_BLU= C_MAG= C_CYN= C_WHT=
fi
log_info()    { printf "${C_BLU}%s${C_RESET}\n" "$*"; }
log_ok()      { printf "${C_GRN}%s${C_RESET}\n" "$*"; }
log_warn()    { printf "${C_YEL}%s${C_RESET}\n" "$*"; }
log_error()   { printf "${C_RED}%s${C_RESET}\n" "$*"; }


usage() {
echo "Usage: $0 [options]"

echo "Runs all tests for the DSP library."
echo "Options:"
echo "  -t, --type <type>     Set the build type (Debug or Release)"
echo "  -v, --verbose         Enable verbose output"
echo "      --lto             Enable Link Time Optimization for Release builds"
echo "  -h, --help            Show this help message"

echo "Alternative modes:"
echo "  --bench               Run benchmarks (from bench_main.c)"
echo "  --ahrs-run <file>     Run AHRS data comparison with specified input data file (Release build)"
}


REQUIRED_UTILS=(
    "realpath"
    "ctest"
)

for util in "${REQUIRED_UTILS[@]}"; do
    if ! command -v "$util" >/dev/null 2>&1; then
        log_error "Required utility is not found: '$util'"
        exit 1
    fi
done

BUILD_TYPE="Debug"
BUILD_TYPE_OVERRIDE=""
RUN_BENCH=false
VERBOSITY="output-on-failure"
AHRS_RUN=
LTO_ENABLED="OFF"
NATIVE_BUILD="OFF"
NO_RUN=false

while [[ $# -gt 0 ]]; do
  case "$1" in
  -t)
    shift
    BUILD_TYPE_OVERRIDE="$1"
    shift

    if [[ "$BUILD_TYPE_OVERRIDE" != "Debug" && "$BUILD_TYPE_OVERRIDE" != "Release" ]]; then
      log_error "Invalid build type: $BUILD_TYPE_OVERRIDE. Allowed values are 'Debug' or 'Release'."
      exit 1
    fi

    ;;
  -v|--verbose)
    VERBOSITY="verbose"
    shift
    ;;
  --bench)
    shift
    RUN_BENCH=true;
    BUILD_TYPE="Release"
    ;;
  --ahrs-run)
    shift
    RUN_BENCH=false; 
    BUILD_TYPE="Release"
    AHRS_RUN=$1

    if [[ ! -f "$AHRS_RUN" ]]; then
      log_error "Specified AHRS input data file does not exist: $AHRS_RUN"
      exit 1
    fi

    shift
    ;;
  --lto)
    shift
    LTO_ENABLED="ON"
    ;;
  --native)
    shift
    NATIVE_BUILD="ON"
    ;;
  --no-run)
    shift
    NO_RUN=true
    ;;
  --*)
    log_error "Error: Unknown flag: $1"
    usage
    exit 1
    ;;

  -*)
    log_error "Unknown option: $1"
    usage
    exit 1
    ;;
  *)
    ;;
  esac
done

if [[ -n "$BUILD_TYPE_OVERRIDE" ]]; then
  BUILD_TYPE="$BUILD_TYPE_OVERRIDE"
fi

echo "Preparing CMake configuration."
mkdir -p "./build/${BUILD_TYPE}"
cmake --log-level=DEBUG \
        -S "." -B "./build/${BUILD_TYPE}" -G Ninja \
        -DCMAKE_EXPORT_COMPILE_COMMANDS=ON \
        -DCMAKE_VERBOSE_MAKEFILE=ON \
        -DCMAKE_BUILD_TYPE=${BUILD_TYPE} \
        -DBUILD_TESTS=ON \
        -DLTO_ENABLED=${LTO_ENABLED} \
        -DNATIVE_BUILD=${NATIVE_BUILD}

echo "Building project (${BUILD_TYPE})."
ninja -C "./build/${BUILD_TYPE}"

if [[ $? -ne 0 ]]; then
  log_error "Build failed"
  exit 1
fi

if [[ "$NO_RUN" == true ]]; then
  exit 0
fi

if [[ "$RUN_BENCH" == true ]]; then
  log_info "Running benchmarks."
  BUILD_TYPE="Release"

  log_info "Running benchmarks."

  "./build/${BUILD_TYPE}/dsp-bench"

  exit "$?"
fi

if [[ -n "$AHRS_RUN" ]]; then
  log_info "Running AHRS data comparison."

  ./"build/${BUILD_TYPE}/ahrs-run" "$AHRS_RUN"

  exit "$?"
fi


ctest --test-dir "./build/${BUILD_TYPE}" "--$VERBOSITY"