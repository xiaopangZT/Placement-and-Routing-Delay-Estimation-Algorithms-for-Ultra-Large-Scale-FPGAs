if(NOT EXISTS "${SOLVER}")
    message(FATAL_ERROR "estimate executable does not exist: ${SOLVER}")
endif()

file(WRITE "${REQUEST_CSV}"
"From,To
SRB_18_95/A_FQ0,SRB_38_57/ZDN[7]
SRB_89_372/ZLE[0],SRB_114_366/ZSSB[1]
SRB_25_119/ZSNA[7],SRB_34_72/ZSNA[7]
SRB_50_398/S_CY,SRB_21_380/S_G3
SRB_80_491/ZLE[0],SRB_74_540/ZSEA[0]
SRB_89_372/ZDS[5],SRB_88_387/ZDS[0]
SRB_28_463/S_HY,SRB_38_478/ZLW[3]
SRB_103_107/ZSNB[3],SRB_112_126/ZDS[6]
SRB_97_86/ZQS[4],SRB_117_241/ISNB[2]
SRB_61_202/IQW[2],SRB_69_328/ZQN[7]
SRB_2_441/ISSA[6],SRB_109_287/A_B4
SRB_111_362/A_GQ0,SRB_118_95/IQS[0]
SRB_34_89/ILN[3],SRB_67_455/IDE[7]
")

execute_process(
    COMMAND "${SOLVER}" -in "${REQUEST_CSV}" -out "${RESULT_CSV}"
    RESULT_VARIABLE estimate_status
    OUTPUT_VARIABLE estimate_output
    ERROR_VARIABLE estimate_error
)
if(NOT estimate_status EQUAL 0)
    message(FATAL_ERROR
        "official estimate invocation failed (${estimate_status})\n"
        "${estimate_output}\n${estimate_error}")
endif()

file(READ "${RESULT_CSV}" actual_result)
string(REPLACE "\r\n" "\n" actual_result "${actual_result}")
set(expected_result
"From,To,Delay
SRB_18_95/A_FQ0,SRB_38_57/ZDN[7],973
SRB_89_372/ZLE[0],SRB_114_366/ZSSB[1],843
SRB_25_119/ZSNA[7],SRB_34_72/ZSNA[7],786
SRB_50_398/S_CY,SRB_21_380/S_G3,997
SRB_80_491/ZLE[0],SRB_74_540/ZSEA[0],915
SRB_89_372/ZDS[5],SRB_88_387/ZDS[0],562
SRB_28_463/S_HY,SRB_38_478/ZLW[3],692
SRB_103_107/ZSNB[3],SRB_112_126/ZDS[6],661
SRB_97_86/ZQS[4],SRB_117_241/ISNB[2],2473
SRB_61_202/IQW[2],SRB_69_328/ZQN[7],1797
SRB_2_441/ISSA[6],SRB_109_287/A_B4,4113
SRB_111_362/A_GQ0,SRB_118_95/IQS[0],3302
SRB_34_89/ILN[3],SRB_67_455/IDE[7],4935
")
if(NOT actual_result STREQUAL expected_result)
    message(FATAL_ERROR
        "official estimate output differs from expected values\n"
        "expected:\n${expected_result}\nactual:\n${actual_result}")
endif()

# 非规范行：CRLF、空行、引号字段（写出解码后的文本）、3 位与 5 位前导零
# 坐标（原样复制）、同一实例、同一 pin、末行没有换行符。期望值来自
# 分块读取改写前的版本，必须逐字节保持。
set(edge_request "${REQUEST_CSV}.edge")
set(edge_result "${RESULT_CSV}.edge")
file(WRITE "${edge_request}"
"From,To\r
SRB_18_95/A_FQ0,SRB_38_57/ZDN[7]\r
\r
\"SRB_89_372/ZLE[0]\",SRB_114_366/ZSSB[1]

SRB_025_119/ZSNA[7],SRB_34_72/ZSNA[7]
SRB_00050_398/S_CY,SRB_21_380/S_G3
SRB_80_491/ZLE[0],\"SRB_74_540/ZSEA[0]\"
SRB_89_372/ZDS[5],SRB_88_387/ZDS[5]
SRB_89_372/ZDS[5],SRB_89_372/ZDS[0]
SRB_89_372/ZDS[5],SRB_89_372/ZDS[5]
SRB_28_463/S_HY,SRB_38_478/ZLW[3]")
execute_process(
    COMMAND "${SOLVER}" -in "${edge_request}" -out "${edge_result}"
    RESULT_VARIABLE edge_status
    ERROR_VARIABLE edge_error
)
if(NOT edge_status EQUAL 0)
    message(FATAL_ERROR
        "edge-case request file was rejected (${edge_status})\n${edge_error}")
endif()
file(READ "${edge_result}" actual_edge)
set(expected_edge
"From,To,Delay
SRB_18_95/A_FQ0,SRB_38_57/ZDN[7],973
SRB_89_372/ZLE[0],SRB_114_366/ZSSB[1],843
SRB_025_119/ZSNA[7],SRB_34_72/ZSNA[7],786
SRB_00050_398/S_CY,SRB_21_380/S_G3,997
SRB_80_491/ZLE[0],SRB_74_540/ZSEA[0],915
SRB_89_372/ZDS[5],SRB_88_387/ZDS[5],474
SRB_89_372/ZDS[5],SRB_89_372/ZDS[0],401
SRB_89_372/ZDS[5],SRB_89_372/ZDS[5],0
SRB_28_463/S_HY,SRB_38_478/ZLW[3],692
")
if(NOT actual_edge STREQUAL expected_edge)
    message(FATAL_ERROR
        "edge-case request output differs from expected values\n"
        "expected:\n${expected_edge}\nactual:\n${actual_edge}")
endif()

set(reverse_result "${RESULT_CSV}.reverse")
execute_process(
    COMMAND "${SOLVER}" -out "${reverse_result}" -in "${REQUEST_CSV}"
    RESULT_VARIABLE reverse_status
)
if(NOT reverse_status EQUAL 0)
    message(FATAL_ERROR "reversed official option order was rejected")
endif()
file(READ "${reverse_result}" actual_reverse)
string(REPLACE "\r\n" "\n" actual_reverse "${actual_reverse}")
if(NOT actual_reverse STREQUAL actual_result)
    message(FATAL_ERROR "reversed option order changed the estimate output")
endif()

execute_process(
    COMMAND "${SOLVER}" --in "${REQUEST_CSV}" --out "${RESULT_CSV}.invalid"
    RESULT_VARIABLE long_option_status
)
if(long_option_status EQUAL 0)
    message(FATAL_ERROR "non-official long options were accepted")
endif()

execute_process(
    COMMAND "${SOLVER}" estimate -in "${REQUEST_CSV}"
        -out "${RESULT_CSV}.invalid"
    RESULT_VARIABLE subcommand_status
)
if(subcommand_status EQUAL 0)
    message(FATAL_ERROR "non-official estimate subcommand was accepted")
endif()

set(non_request_csv "${REQUEST_CSV}.answer")
file(WRITE "${non_request_csv}"
    "From,To,delay\nSRB_18_95/A_FQ0,SRB_38_57/ZDN[7],886\n")
execute_process(
    COMMAND "${SOLVER}" -in "${non_request_csv}"
        -out "${RESULT_CSV}.invalid"
    RESULT_VARIABLE non_request_status
)
if(non_request_status EQUAL 0)
    message(FATAL_ERROR "non-request CSV header was accepted")
endif()

message(STATUS "official estimate interface and output are stable")
