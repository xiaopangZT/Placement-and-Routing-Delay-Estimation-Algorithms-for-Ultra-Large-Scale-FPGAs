# CTest 脚本：离线实验工具 vtr_exact_estimate_lab 从原始镜像文件读表时，
# 输出必须与 estimate（嵌入的压缩镜像）逐字节相同；-stop 两种模式与
# -timing 也必须正常结束。请求取公开答案的前 20000 行（去掉 delay 列），
# 分块用 1 MB，使批处理跨多块。
#
#   cmake -DESTIMATE=<estimate> -DLAB=<vtr_exact_estimate_lab>
#         -DARCH=<architecture.bin> -DLOOKAHEAD=<router_lookahead.bin>
#         [-DTI=<ti_tables.bin>] -DANSWERS=<delay_estimate_ans.csv>
#         -DWORK=<dir> -P estimate_lab.cmake

foreach(variable IN ITEMS ESTIMATE LAB ARCH LOOKAHEAD ANSWERS WORK)
    if(NOT DEFINED ${variable})
        message(FATAL_ERROR "estimate_lab.cmake: ${variable} is not set")
    endif()
endforeach()
file(MAKE_DIRECTORY "${WORK}")

file(STRINGS "${ANSWERS}" lines LIMIT_COUNT 20001)
list(POP_FRONT lines header)
if(NOT header MATCHES "^From,To,")
    message(FATAL_ERROR "unexpected answer header: ${header}")
endif()
set(requests "From,To\n")
foreach(line IN LISTS lines)
    string(REGEX REPLACE ",[0-9]+$" "" request "${line}")
    string(APPEND requests "${request}\n")
endforeach()
set(request_csv "${WORK}/requests.csv")
file(WRITE "${request_csv}" "${requests}")

set(ti_arguments "")
if(DEFINED TI AND NOT TI STREQUAL "")
    set(ti_arguments -ti "${TI}")
endif()

execute_process(
    COMMAND "${ESTIMATE}" -in "${request_csv}" -out "${WORK}/estimate.csv"
    RESULT_VARIABLE estimate_status
    ERROR_VARIABLE estimate_error)
if(NOT estimate_status EQUAL 0)
    message(FATAL_ERROR "estimate failed (${estimate_status}): ${estimate_error}")
endif()

execute_process(
    COMMAND "${LAB}" -arch "${ARCH}" -lookahead "${LOOKAHEAD}" ${ti_arguments}
        -in "${request_csv}" -out "${WORK}/lab.csv" -chunk-mb 1 -timing
    RESULT_VARIABLE lab_status
    ERROR_VARIABLE lab_error)
if(NOT lab_status EQUAL 0)
    message(FATAL_ERROR "estimate_lab failed (${lab_status}): ${lab_error}")
endif()
if(NOT lab_error MATCHES "estimate_lab: 20000 rows")
    message(FATAL_ERROR "estimate_lab -timing did not report the rows: "
        "${lab_error}")
endif()
file(SHA256 "${WORK}/estimate.csv" estimate_hash)
file(SHA256 "${WORK}/lab.csv" lab_hash)
if(NOT estimate_hash STREQUAL lab_hash)
    message(FATAL_ERROR "estimate_lab output differs from estimate")
endif()

foreach(stop IN ITEMS parse estimate)
    execute_process(
        COMMAND "${LAB}" -arch "${ARCH}" -lookahead "${LOOKAHEAD}"
            ${ti_arguments} -in "${request_csv}" -stop ${stop} -timing
        RESULT_VARIABLE stop_status
        ERROR_VARIABLE stop_error)
    if(NOT stop_status EQUAL 0 OR NOT stop_error MATCHES "20000 rows")
        message(FATAL_ERROR
            "estimate_lab -stop ${stop} failed (${stop_status}): ${stop_error}")
    endif()
endforeach()

# 官方接口之外的参数组合：缺 -out 且没有 -stop 时是用法错误（退出码 2）。
execute_process(
    COMMAND "${LAB}" -arch "${ARCH}" -lookahead "${LOOKAHEAD}"
        -in "${request_csv}"
    RESULT_VARIABLE usage_status
    OUTPUT_QUIET ERROR_QUIET)
if(NOT usage_status EQUAL 2)
    message(FATAL_ERROR "estimate_lab without -out should exit 2, got "
        "${usage_status}")
endif()
message(STATUS "estimate_lab matches estimate on 20000 requests")
