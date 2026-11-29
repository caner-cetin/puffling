# SPDX-License-Identifier: GPL-2.0-or-later
cmake_minimum_required(VERSION 3.21)

# Compile through ccache when it is installed, so build/release,
# build/engine-cm and the sanitizer builds share one object cache. Without
# ccache the build is unchanged.
find_program(PUFFLING_CCACHE ccache)
if(PUFFLING_CCACHE)
	set(CMAKE_C_COMPILER_LAUNCHER "${PUFFLING_CCACHE}")
	set(CMAKE_CXX_COMPILER_LAUNCHER "${PUFFLING_CCACHE}")
	message(STATUS "puffling: compiling through ${PUFFLING_CCACHE}")
endif()

project(puffling C CXX)

# A bare cmake -S puffling -B build used to land on -O0. Default to the same
# Release build the justfile asks for; an explicit type still wins.
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
	set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
	message(STATUS "puffling: CMAKE_BUILD_TYPE unset, defaulting to Release")
endif()

set(CMAKE_C_STANDARD 23)
set(CMAKE_CXX_STANDARD 17)

include(CheckCCompilerFlag)
include(CheckCXXCompilerFlag)

# A ThreadSanitizer build is the only way to see the beam's and the
# optimizers' shared state; the warning set cannot. It is a separate
# build directory, and it turns LTO off because the two do not combine.
option(PUFFLING_TSAN "Build with ThreadSanitizer for race checks (slow)" OFF)
# Pattern initialization exposes reads of uninitialized automatic
# variables; results must stay identical, so it is a checking build only.
option(PUFFLING_AUTO_VAR_INIT "Initialize automatic variables to a pattern" OFF)

if(PUFFLING_TSAN)
	set(CMAKE_REQUIRED_LINK_OPTIONS "-fsanitize=thread")
	check_c_compiler_flag("-fsanitize=thread" PUFFLING_HAS_TSAN)
	unset(CMAKE_REQUIRED_LINK_OPTIONS)
	if(PUFFLING_HAS_TSAN)
		add_compile_options(-fsanitize=thread -g -O1)
		add_link_options(-fsanitize=thread)
		message(STATUS "puffling: ThreadSanitizer enabled")
	else()
		message(FATAL_ERROR "puffling: PUFFLING_TSAN requested but -fsanitize=thread is unsupported")
	endif()
endif()

if(PUFFLING_AUTO_VAR_INIT)
	check_c_compiler_flag("-ftrivial-auto-var-init=pattern" PUFFLING_HAS_AUTO_VAR_INIT)
	if(PUFFLING_HAS_AUTO_VAR_INIT)
		add_compile_options(-ftrivial-auto-var-init=pattern)
		message(STATUS "puffling: automatic variables initialized to a pattern")
	else()
		message(FATAL_ERROR "puffling: PUFFLING_AUTO_VAR_INIT requested but -ftrivial-auto-var-init=pattern is unsupported")
	endif()
endif()

# AddressSanitizer and UndefinedBehaviorSanitizer builds. These are
# checking builds in separate directories: -fno-sanitize-recover=all stops
# at the first finding instead of printing and continuing, and the frame
# pointer and debug info keep a report actionable. LTO and PGO are turned
# off below because neither combines with the instrumentation. Both
# options stay off by default; a normal Release build is unchanged.
option(PUFFLING_ASAN "Build with AddressSanitizer" OFF)
option(PUFFLING_UBSAN "Build with UndefinedBehaviorSanitizer" OFF)

set(PUFFLING_SANITIZERS "")
if(PUFFLING_ASAN)
	list(APPEND PUFFLING_SANITIZERS address)
endif()
if(PUFFLING_UBSAN)
	list(APPEND PUFFLING_SANITIZERS undefined)
endif()
if(PUFFLING_SANITIZERS)
	string(JOIN "," PUFFLING_SANITIZE_LIST ${PUFFLING_SANITIZERS})
	set(PUFFLING_SANITIZE_FLAG "-fsanitize=${PUFFLING_SANITIZE_LIST}")
	set(CMAKE_REQUIRED_LINK_OPTIONS "${PUFFLING_SANITIZE_FLAG}")
	check_c_compiler_flag("${PUFFLING_SANITIZE_FLAG}" PUFFLING_HAS_SANITIZE_C)
	check_cxx_compiler_flag("${PUFFLING_SANITIZE_FLAG}" PUFFLING_HAS_SANITIZE_CXX)
	unset(CMAKE_REQUIRED_LINK_OPTIONS)
	if(NOT PUFFLING_HAS_SANITIZE_C OR NOT PUFFLING_HAS_SANITIZE_CXX)
		message(FATAL_ERROR "puffling: PUFFLING_ASAN/PUFFLING_UBSAN requested but ${PUFFLING_SANITIZE_FLAG} is unsupported")
	endif()
	set(PUFFLING_SANITIZE_OPTIONS
		"${PUFFLING_SANITIZE_FLAG}"
		-fno-sanitize-recover=all
		-fno-omit-frame-pointer
		-g)
	message(STATUS "puffling: sanitizers enabled: ${PUFFLING_SANITIZERS}")
endif()

set(ODFE_CODE ${CMAKE_CURRENT_SOURCE_DIR}/third-party/odfe/code)

# The engine the private TAS runs is the vendored oDFe, and its collision
# plane tests are double precision. src/cm_trace_odfe.c is that trace with
# the visit stamp made thread-local, because the parallel searches step
# many pmoves through the same collision model. The arithmetic is oDFe's.
set(PUFFLING_CM_TRACE ${CMAKE_CURRENT_SOURCE_DIR}/src/cm_trace_odfe.c)

set(PUFFLING_SOURCES
	src/main.c
	src/gate.c
	src/courses.c
	src/verify.c
	src/sha256.c
	src/shim.c
	src/snap.c
	src/sim.c
	src/plan.c
	src/search.c
	src/beamlogic.c
	src/followcost.c
	src/contactclass.c
	src/latticekey.c
	src/par.c
	src/cpmact.c
	src/yaw.c
	src/simstate.c
	src/follow.c
	src/stitch.c
	src/prestart.c
	src/dp.c
	src/hop.c
	src/lattice.c
	src/optim.c
	src/scriptoptim.c
	src/tbeam.c
	src/ruler.c
	src/planruler.c
	src/archive.c
	src/view.c
	src/navgeom.c
	src/envelope.c
	src/launch.c
	src/arc.c
	src/platforms.c
	src/platcache.c
	src/platroute.c
	src/platwalls.c
	src/platchain.c
	src/nav.cpp
	third-party/cjson/cJSON.c
	third-party/recast/Source/Recast.cpp
	third-party/recast/Source/RecastAlloc.cpp
	third-party/recast/Source/RecastArea.cpp
	third-party/recast/Source/RecastAssert.cpp
	third-party/recast/Source/RecastFilter.cpp
	third-party/recast/Source/RecastRasterization.cpp
	src/refine.c
	src/refinebeam.c
	src/refinehops.c
	src/refineglobal.c
	src/optwrap.cpp
	${ODFE_CODE}/qcommon/cm_load.c
	${ODFE_CODE}/qcommon/cm_test.c
	${PUFFLING_CM_TRACE}
	${ODFE_CODE}/qcommon/cm_patch.c
	${ODFE_CODE}/qcommon/cm_polylib.c
	${ODFE_CODE}/qcommon/q_math.c
	${ODFE_CODE}/qcommon/q_shared.c
	${ODFE_CODE}/qcommon/md4.c
	src/bg_pmove_cpm.c
	src/bg_slidemove_cpm.c
)

add_executable(puffling ${PUFFLING_SOURCES})

# Link-time optimization across the simulator's translation units. The
# movement code, the collision model and the search are one binary and the
# per-tick path crosses all three, so IPO lets the hot calls inline. It
# changes code generation, not results; every plan is checked byte for byte.
include(CheckIPOSupported)
if(PUFFLING_TSAN)
	set(PUFFLING_IPO_SUPPORTED FALSE)
	set(PUFFLING_IPO_MESSAGE "disabled for ThreadSanitizer")
elseif(PUFFLING_ASAN OR PUFFLING_UBSAN)
	set(PUFFLING_IPO_SUPPORTED FALSE)
	set(PUFFLING_IPO_MESSAGE "disabled for sanitizer builds")
else()
	check_ipo_supported(RESULT PUFFLING_IPO_SUPPORTED OUTPUT PUFFLING_IPO_MESSAGE LANGUAGES C CXX)
endif()
if(PUFFLING_IPO_SUPPORTED)
	set_target_properties(puffling PROPERTIES INTERPROCEDURAL_OPTIMIZATION TRUE)
	message(STATUS "puffling: puffling builds with interprocedural optimization")
else()
	message(STATUS "puffling: interprocedural optimization unavailable: ${PUFFLING_IPO_MESSAGE}")
endif()

# Profile-guided optimization. `just tas-pgo` trains a profile from the
# current sources and writes it here; every later Release build of the
# simulator picks it up. This is a cache path, not an on/off switch: a
# missing file just means a normal build. The check is deliberately at
# configure time, so `just tas-sim` rebuilds with the profile as soon as
# one exists. Only the puffling target uses it: the Unity suite does not
# share the trained code and would only emit profile-mismatch warnings.
set(PUFFLING_PGO_PROFILE "${CMAKE_CURRENT_SOURCE_DIR}/build/pgo/puffling.profdata"
	CACHE FILEPATH "Cached LLVM profile for puffling Release builds (written by tools/pgo-build.sh)")

set(PUFFLING_PGO_ACTIVE FALSE)
set(PUFFLING_PGO_HAVE_PROFILE FALSE)
if(PUFFLING_PGO_PROFILE AND EXISTS "${PUFFLING_PGO_PROFILE}")
	set(PUFFLING_PGO_HAVE_PROFILE TRUE)
endif()

if(CMAKE_BUILD_TYPE STREQUAL "Release")
	if(NOT PUFFLING_PGO_PROFILE)
		# The instrumented profile-generation build clears the path so it
		# cannot accidentally consume the profile it is about to replace.
		message(STATUS "puffling: PGO disabled for this build")
	elseif(PUFFLING_TSAN)
		if(PUFFLING_PGO_HAVE_PROFILE)
			message(STATUS "puffling: PGO disabled for ThreadSanitizer (profile ignored)")
		endif()
	elseif(PUFFLING_ASAN OR PUFFLING_UBSAN)
		if(PUFFLING_PGO_HAVE_PROFILE)
			message(STATUS "puffling: PGO disabled for sanitizer builds (profile ignored)")
		endif()
	elseif(PUFFLING_AUTO_VAR_INIT)
		if(PUFFLING_PGO_HAVE_PROFILE)
			# The profile describes the normal Release binary, while the
			# checking build deliberately initializes every automatic
			# variable to a pattern. Mixing the two changes code generation
			# for a build whose results are meant to be compared, and its
			# mismatched functions would only add warnings.
			message(STATUS "puffling: PGO disabled with PUFFLING_AUTO_VAR_INIT (checking build uses a different binary)")
		endif()
	elseif(NOT PUFFLING_PGO_HAVE_PROFILE)
		message(STATUS "puffling: no PGO profile at ${PUFFLING_PGO_PROFILE}; building without profile-guided optimization (just tas-pgo generates one)")
	elseif(NOT CMAKE_C_COMPILER_ID MATCHES "Clang" OR NOT CMAKE_CXX_COMPILER_ID MATCHES "Clang")
		message(STATUS "puffling: PGO profile found but the compiler is not Clang; building without profile-guided optimization")
	else()
		set(PUFFLING_PGO_ACTIVE TRUE)
	endif()
endif()

if(PUFFLING_PGO_ACTIVE)
	message(STATUS "puffling: Release PGO profile in use: ${PUFFLING_PGO_PROFILE}")
	# The profile must be visible at compile time for the frontend branch
	# weights and at link time for LTO. It changes code layout and inlining,
	# never arithmetic: the movement sources keep -ffp-contract=off.
	target_compile_options(puffling PRIVATE "-fprofile-instr-use=${PUFFLING_PGO_PROFILE}")
	target_link_options(puffling PRIVATE "-fprofile-instr-use=${PUFFLING_PGO_PROFILE}")
endif()

# The CPM source is the only pmove now, so it uses the standard bg_pmove.c
# symbol names. src/bg_local.h carries the game-side constants the pmove
# needs; oDFe ships the client and its shared game header, not the full
# QVM game sources.
target_include_directories(puffling PRIVATE
	${CMAKE_CURRENT_SOURCE_DIR}/src
)
# The engine and third-party headers are vendored. Mark them system so
# their inline code does not add warnings that belong to their own builds,
# not ours.
target_include_directories(puffling SYSTEM PRIVATE
	${CMAKE_CURRENT_SOURCE_DIR}/third-party/cjson
	${CMAKE_CURRENT_SOURCE_DIR}/third-party/recast/Include
	${CMAKE_CURRENT_SOURCE_DIR}/third-party/stb
	${ODFE_CODE}/qcommon
	${ODFE_CODE}/game
)

# The DeFRaG qagame runs as QVM bytecode: one float operation per VM
# instruction, so no fma contraction. Compile the movement sources with
# contraction off to match it bit for bit. The collision model files keep
# the engine build's own flags (default -O3, default contraction) so traces
# are bitwise identical to the running engine binary on the same machine.
set_source_files_properties(
	src/bg_pmove_cpm.c
	src/bg_slidemove_cpm.c
	PROPERTIES COMPILE_OPTIONS "-ffp-contract=off;-O3")

# Compile the simulator's own translation units for the host CPU. The
# engine's collision files (cm_*.c) are deliberately left out: their traces
# are compared bit for bit with the running engine, so they keep the flags
# the engine build uses on this machine.
set(PUFFLING_SIM_CPU_FLAGS "")
include(CheckCCompilerFlag)
if(APPLE AND CMAKE_SYSTEM_PROCESSOR STREQUAL "arm64")
	check_c_compiler_flag("-mcpu=native" PUFFLING_HAS_MCPU_NATIVE)
	if(PUFFLING_HAS_MCPU_NATIVE)
		set(PUFFLING_SIM_CPU_FLAGS "-mcpu=native")
	endif()
else()
	check_c_compiler_flag("-march=native" PUFFLING_HAS_MARCH_NATIVE)
	if(PUFFLING_HAS_MARCH_NATIVE)
		set(PUFFLING_SIM_CPU_FLAGS "-march=native")
	endif()
endif()
if(PUFFLING_SIM_CPU_FLAGS)
	set_property(SOURCE
		src/sim.c
		src/search.c
		src/beamlogic.c
		src/lattice.c
		src/optim.c
		src/latticekey.c
		src/contactclass.c
		src/refine.c
		src/refinebeam.c
		src/refinehops.c
		src/refineglobal.c
		src/plan.c
		src/cpmact.c
		src/simstate.c
		src/hop.c
		src/dp.c
		src/tbeam.c
		src/bg_pmove_cpm.c
		src/bg_slidemove_cpm.c
		APPEND PROPERTY COMPILE_OPTIONS "${PUFFLING_SIM_CPU_FLAGS}")
	message(STATUS "puffling: simulator sources build for the host CPU (${PUFFLING_SIM_CPU_FLAGS})")
endif()

# Collision-trace counters for a diagnostic build (not on by default). Set
# PUFFLING_TRACE_STATS=1 in the environment at run time to print a summary
# to stderr at exit: CM_BoxTrace/CM_Trace calls, capsule and position
# traces, tree nodes, leaves, leaf entry counts, brush/patch tests and
# back-to-back repeated queries. The counters never change a trace result,
# and the default build has no stats code at all.
option(PUFFLING_TRACE_STATS "Count collision trace work (diagnostic build)" OFF)
if(PUFFLING_TRACE_STATS)
	target_compile_definitions(puffling PRIVATE PUFFLING_TRACE_STATS=1)
	message(STATUS "puffling: collision trace statistics enabled")
endif()

# The profile build (`just tas-profile`): Tracy zones around hop rolls,
# lattice expansions, optim rolls and merges, for tracy-capture and
# tracy-csvexport. The client library is Homebrew's (brew install tracy),
# the same version as its capture tools. Off by default: the default
# binary has no Tracy code.
option(PUFFLING_TRACY "Tracy zones in the puffling binary" OFF)
option(PUFFLING_TRACY_HOT "Tracy zones in per-move code (simStep) too" OFF)
if(PUFFLING_TRACY)
	find_package(Threads REQUIRED)
	find_package(Tracy CONFIG REQUIRED HINTS /opt/homebrew/lib/cmake/Tracy)
	target_link_libraries(puffling PRIVATE Tracy::TracyClient)
	target_compile_definitions(puffling PRIVATE PUFFLING_TRACY=1)
	if(PUFFLING_TRACY_HOT)
		target_compile_definitions(puffling PRIVATE PUFFLING_TRACY_HOT=1)
	endif()
	message(STATUS "puffling: Tracy zones on (hot zones: ${PUFFLING_TRACY_HOT})")
endif()

find_package(NLopt QUIET)
if(NLopt_FOUND)
	target_link_libraries(puffling PRIVATE NLopt::nlopt)
	target_compile_definitions(puffling PRIVATE PUFFLING_HAVE_NLOPT=1)
	message(STATUS "puffling: nlopt found")
endif()

find_package(Eigen3 QUIET)
find_package(libcmaes QUIET PATHS ${CMAKE_CURRENT_SOURCE_DIR}/third-party/libcmaes/build)
if(libcmaes_FOUND AND Eigen3_FOUND)
	target_link_libraries(puffling PRIVATE libcmaes::cmaes)
	target_include_directories(puffling PRIVATE
		${EIGEN3_INCLUDE_DIR}
		/opt/homebrew/include/eigen3
		${CMAKE_CURRENT_SOURCE_DIR}/third-party/libcmaes/include
		${CMAKE_CURRENT_SOURCE_DIR}/third-party/libcmaes/build/include)
	target_compile_definitions(puffling PRIVATE PUFFLING_HAVE_CMAES=1)
	message(STATUS "puffling: libcmaes found")
endif()

# The C test suite (Unity). It links only the pure helpers: no data files,
# no game data, no subprocess.
enable_testing()

add_executable(puffling_tests
	test/main.c
	test/support.c
	test/test_cpm.c
	test/test_follow.c
	test/test_search.c
	test/test_plan.c
	test/test_xalloc.c
	third-party/unity/unity.c
	src/cpmact.c
	src/plan.c
	src/beamlogic.c
	src/followcost.c
	src/contactclass.c
	src/latticekey.c
	src/snap.c
)

target_include_directories(puffling_tests PRIVATE
	${CMAKE_CURRENT_SOURCE_DIR}/test
	${CMAKE_CURRENT_SOURCE_DIR}/src
)
target_include_directories(puffling_tests SYSTEM PRIVATE
	${CMAKE_CURRENT_SOURCE_DIR}/third-party/cjson
	${CMAKE_CURRENT_SOURCE_DIR}/third-party/unity
	${ODFE_CODE}/qcommon
	${ODFE_CODE}/game
)

target_compile_definitions(puffling_tests PRIVATE
	UNITY_INCLUDE_DOUBLE
	UNITY_SUPPORT_64
)

# The nav cache's mmap layout is only exercised with a cache whose section
# lengths are not multiples of 4. This target links the real writer and
# loader over the simulator sources so a misaligned typed read trips UBSan;
# the graph is synthetic, so it needs no BSP, game data or subprocess.
set(PUFFLING_NAVCACHE_TEST_SOURCES ${PUFFLING_SOURCES})
list(REMOVE_ITEM PUFFLING_NAVCACHE_TEST_SOURCES src/main.c)
list(PREPEND PUFFLING_NAVCACHE_TEST_SOURCES test/test_navcache.cpp)
add_executable(puffling_navcache_tests ${PUFFLING_NAVCACHE_TEST_SOURCES})

target_include_directories(puffling_navcache_tests PRIVATE
	${CMAKE_CURRENT_SOURCE_DIR}/test
	${CMAKE_CURRENT_SOURCE_DIR}/src
)
target_include_directories(puffling_navcache_tests SYSTEM PRIVATE
	${CMAKE_CURRENT_SOURCE_DIR}/third-party/cjson
	${CMAKE_CURRENT_SOURCE_DIR}/third-party/recast/Include
	${CMAKE_CURRENT_SOURCE_DIR}/third-party/stb
	${ODFE_CODE}/qcommon
	${ODFE_CODE}/game
)
target_compile_definitions(puffling_navcache_tests PRIVATE
	PUFFLING_NAV_CACHE_SELFTEST=1
)

# The test reuses the simulator's sources; mirror the optional libraries so
# their conditional code compiles the same way it does for puffling.
if(NLopt_FOUND)
	target_link_libraries(puffling_navcache_tests PRIVATE NLopt::nlopt)
	target_compile_definitions(puffling_navcache_tests PRIVATE PUFFLING_HAVE_NLOPT=1)
endif()
if(libcmaes_FOUND AND Eigen3_FOUND)
	target_link_libraries(puffling_navcache_tests PRIVATE libcmaes::cmaes)
	target_include_directories(puffling_navcache_tests PRIVATE
		${EIGEN3_INCLUDE_DIR}
		/opt/homebrew/include/eigen3
		${CMAKE_CURRENT_SOURCE_DIR}/third-party/libcmaes/include
		${CMAKE_CURRENT_SOURCE_DIR}/third-party/libcmaes/build/include)
	target_compile_definitions(puffling_navcache_tests PRIVATE PUFFLING_HAVE_CMAES=1)
endif()

# The sanitizer flags go on both test binaries too: the cache self-test is
# only worth running when navCacheLoad's reads are instrumented.
if(PUFFLING_SANITIZE_OPTIONS)
	foreach(target puffling puffling_tests puffling_navcache_tests)
		target_compile_options(${target} PRIVATE ${PUFFLING_SANITIZE_OPTIONS})
		target_link_options(${target} PRIVATE ${PUFFLING_SANITIZE_OPTIONS})
	endforeach()
endif()

# Warnings cover puffling's own files only. The vendored engine, Recast,
# cJSON, Unity and libcmaes sources keep the warning state they ship with,
# so their output does not bury ours. Every flag is probed first: a
# compiler that lacks one reports it as unsupported instead of stopping
# the build. The C++ files get the same list without the C-only flags.
#
# -Wconversion/-Wfloat-conversion, -Wdouble-promotion, -Wfloat-equal and
# -Wbad-function-cast are deliberately off: the platform report and
# geometry code produce hundreds of float promotion/cast warnings that
# are not actionable.

set(PUFFLING_C_WARNING_FLAGS
	-Wall
	-Wextra
	-Wsign-conversion
	-Wswitch-enum
	-Wformat=2
	-Wnull-dereference
	-Wcast-qual
	-Wwrite-strings
	-Wvla
	-Wstrict-prototypes
	-Wmissing-prototypes
	-Wold-style-definition
	-Wshadow
	-Wshift-sign-overflow
	-Wshift-overflow
	-Wconditional-uninitialized
	-Wsometimes-uninitialized
	-Wenum-conversion
	-Wcovered-switch-default
	-Wsizeof-pointer-memaccess
	-Wsizeof-array-argument
	-Wcast-align
	-Wcomma
	-Wundef
	-Wimplicit-fallthrough
	-Wpointer-arith
	-Wmissing-variable-declarations
	-Wduplicate-enum
	-Wunused-macros
	-Wnewline-eof
	-Wloop-analysis
	-Wnull-pointer-arithmetic
	-Warray-bounds-pointer-arithmetic
	-Wstring-plus-int
	-Wformat-overflow
	-Wformat-truncation
	-Wcast-function-type
	-Wmissing-braces
	-Wlogical-not-parentheses
	-Wmissing-declarations
	-Wredundant-decls
	-Wnested-externs
	-Watomic-implicit-seq-cst
	-Wreserved-identifier)

set(PUFFLING_CXX_WARNING_FLAGS
	-Wall
	-Wextra
	-Wsign-conversion
	-Wswitch-enum
	-Wformat=2
	-Wnull-dereference
	-Wcast-qual
	-Wwrite-strings
	-Wvla
	-Wshadow
	-Wshift-sign-overflow
	-Wshift-overflow
	-Wconditional-uninitialized
	-Wsometimes-uninitialized
	-Wenum-conversion
	-Wcovered-switch-default
	-Wsizeof-pointer-memaccess
	-Wsizeof-array-argument
	-Wcast-align
	-Wcomma
	-Wundef
	-Wimplicit-fallthrough
	-Wpointer-arith
	-Wmissing-variable-declarations
	-Wduplicate-enum
	-Wunused-macros
	-Wnewline-eof
	-Wloop-analysis
	-Wrange-loop-analysis
	-Wpessimizing-move
	-Wredundant-move
	-Wmove)

function(puffling_probe_warning_flags language flagsVar outVar)
	set(enabled "")
	set(missing "")
	foreach(flag IN LISTS ${flagsVar})
		string(MAKE_C_IDENTIFIER "PUFFLING_${language}_${flag}" cacheVar)
		if(language STREQUAL "C")
			check_c_compiler_flag("${flag}" ${cacheVar})
		else()
			check_cxx_compiler_flag("${flag}" ${cacheVar})
		endif()
		if(${cacheVar})
			list(APPEND enabled "${flag}")
		else()
			list(APPEND missing "${flag}")
		endif()
	endforeach()
	set(${outVar} "${enabled}" PARENT_SCOPE)
	set(${outVar}_UNSUPPORTED "${missing}" PARENT_SCOPE)
endfunction()

puffling_probe_warning_flags(C PUFFLING_C_WARNING_FLAGS PUFFLING_C_WARNINGS)
puffling_probe_warning_flags(CXX PUFFLING_CXX_WARNING_FLAGS PUFFLING_CXX_WARNINGS)

message(STATUS "puffling: C warnings enabled: ${PUFFLING_C_WARNINGS}")
if(PUFFLING_C_WARNINGS_UNSUPPORTED)
	message(STATUS "puffling: C warnings unsupported here: ${PUFFLING_C_WARNINGS_UNSUPPORTED}")
endif()
message(STATUS "puffling: C++ warnings enabled: ${PUFFLING_CXX_WARNINGS}")
if(PUFFLING_CXX_WARNINGS_UNSUPPORTED)
	message(STATUS "puffling: C++ warnings unsupported here: ${PUFFLING_CXX_WARNINGS_UNSUPPORTED}")
endif()

file(GLOB PUFFLING_WARNING_C_SOURCES CONFIGURE_DEPENDS
	${CMAKE_CURRENT_SOURCE_DIR}/src/*.c
	${CMAKE_CURRENT_SOURCE_DIR}/test/*.c)
# src/cm_trace_odfe.c is the oDFe collision trace, not simulator code. It
# keeps the engine's flags for the same reason the vendored cm_*.c files
# do: its traces are compared bit for bit with the running engine.
list(REMOVE_ITEM PUFFLING_WARNING_C_SOURCES ${CMAKE_CURRENT_SOURCE_DIR}/src/cm_trace_odfe.c)
file(GLOB PUFFLING_WARNING_CXX_SOURCES CONFIGURE_DEPENDS
	${CMAKE_CURRENT_SOURCE_DIR}/src/*.cpp
	${CMAKE_CURRENT_SOURCE_DIR}/test/*.cpp)
set_property(SOURCE ${PUFFLING_WARNING_C_SOURCES}
	APPEND PROPERTY COMPILE_OPTIONS ${PUFFLING_C_WARNINGS})
set_property(SOURCE ${PUFFLING_WARNING_CXX_SOURCES}
	APPEND PROPERTY COMPILE_OPTIONS ${PUFFLING_CXX_WARNINGS})

add_dependencies(puffling_tests puffling)
add_test(NAME puffling COMMAND puffling_tests WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR})
add_test(NAME navcache COMMAND puffling_navcache_tests WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR})
