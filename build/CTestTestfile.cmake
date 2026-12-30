# CMake generated Testfile for 
# Source directory: /home/kami/motion-guard
# Build directory: /home/kami/motion-guard/build
# 
# This file includes the relevant testing commands required for 
# testing this directory and lists subdirectories to be tested as well.
add_test([=[TestEthercatL2]=] "/home/kami/motion-guard/build/test_ethercat_l2")
set_tests_properties([=[TestEthercatL2]=] PROPERTIES  _BACKTRACE_TRIPLES "/home/kami/motion-guard/CMakeLists.txt;145;add_test;/home/kami/motion-guard/CMakeLists.txt;0;")
add_test([=[TestCanfdBus]=] "/home/kami/motion-guard/build/test_canfd_bus")
set_tests_properties([=[TestCanfdBus]=] PROPERTIES  _BACKTRACE_TRIPLES "/home/kami/motion-guard/CMakeLists.txt;149;add_test;/home/kami/motion-guard/CMakeLists.txt;0;")
add_test([=[TestMotionCbf]=] "/home/kami/motion-guard/build/test_motion_cbf")
set_tests_properties([=[TestMotionCbf]=] PROPERTIES  _BACKTRACE_TRIPLES "/home/kami/motion-guard/CMakeLists.txt;153;add_test;/home/kami/motion-guard/CMakeLists.txt;0;")
add_test([=[TestIso15066SsmA3]=] "/home/kami/motion-guard/build/test_iso15066_ssm_a3")
set_tests_properties([=[TestIso15066SsmA3]=] PROPERTIES  _BACKTRACE_TRIPLES "/home/kami/motion-guard/CMakeLists.txt;157;add_test;/home/kami/motion-guard/CMakeLists.txt;0;")
add_test([=[TestSurgicalTsn]=] "/home/kami/motion-guard/build/test_surgical_tsn")
set_tests_properties([=[TestSurgicalTsn]=] PROPERTIES  _BACKTRACE_TRIPLES "/home/kami/motion-guard/CMakeLists.txt;161;add_test;/home/kami/motion-guard/CMakeLists.txt;0;")
add_test([=[TestSentinelPlugin]=] "/home/kami/motion-guard/build/test_plugin")
set_tests_properties([=[TestSentinelPlugin]=] PROPERTIES  _BACKTRACE_TRIPLES "/home/kami/motion-guard/CMakeLists.txt;172;add_test;/home/kami/motion-guard/CMakeLists.txt;0;")
add_test([=[TestMotionTier1Tier2Pipeline]=] "/home/kami/motion-guard/build/test_motion_tier1_tier2_pipeline")
set_tests_properties([=[TestMotionTier1Tier2Pipeline]=] PROPERTIES  _BACKTRACE_TRIPLES "/home/kami/motion-guard/CMakeLists.txt;183;add_test;/home/kami/motion-guard/CMakeLists.txt;0;")
add_test([=[TestCenturyDispatchMotion]=] "/home/kami/motion-guard/build/test_century_dispatch")
set_tests_properties([=[TestCenturyDispatchMotion]=] PROPERTIES  _BACKTRACE_TRIPLES "/home/kami/motion-guard/CMakeLists.txt;196;add_test;/home/kami/motion-guard/CMakeLists.txt;0;")
add_test([=[TestAryoMotionCentury]=] "/home/kami/motion-guard/build/aryo-motion" "verify-century")
set_tests_properties([=[TestAryoMotionCentury]=] PROPERTIES  _BACKTRACE_TRIPLES "/home/kami/motion-guard/CMakeLists.txt;244;add_test;/home/kami/motion-guard/CMakeLists.txt;0;")
add_test([=[TestAryoMotionOnnx]=] "/home/kami/motion-guard/build/aryo-motion" "verify-onnx")
set_tests_properties([=[TestAryoMotionOnnx]=] PROPERTIES  _BACKTRACE_TRIPLES "/home/kami/motion-guard/CMakeLists.txt;245;add_test;/home/kami/motion-guard/CMakeLists.txt;0;")
add_test([=[TestCbmcMotionFormal]=] "/usr/bin/cbmc" "-DCB_FORMAL_CBMC=1" "/home/kami/motion-guard/tests/formal/cbmc_motion_proof.c" "--bounds-check" "--pointer-check" "--signed-overflow-check" "--unsigned-overflow-check" "--undefined-shift-check" "--unwind" "66" "--unwinding-assertions")
set_tests_properties([=[TestCbmcMotionFormal]=] PROPERTIES  _BACKTRACE_TRIPLES "/home/kami/motion-guard/CMakeLists.txt;254;add_test;/home/kami/motion-guard/CMakeLists.txt;0;")
add_test([=[TestZ3MotionFormal]=] "/home/kami/sentinel-docs/.docs_venv/bin/python3" "/home/kami/motion-guard/tests/formal/z3_motion_proof.py")
set_tests_properties([=[TestZ3MotionFormal]=] PROPERTIES  _BACKTRACE_TRIPLES "/home/kami/motion-guard/CMakeLists.txt;270;add_test;/home/kami/motion-guard/CMakeLists.txt;0;")
