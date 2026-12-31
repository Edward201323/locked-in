#pragma once
#include <cstdint>
struct task_vm_info_data_t { uint64_t phys_footprint = 0; };
using mach_msg_type_number_t = unsigned;
using task_info_t = int*;
const int TASK_VM_INFO = 22, KERN_SUCCESS = 0;
const mach_msg_type_number_t TASK_VM_INFO_COUNT = 1;
inline int mach_task_self() { return 0; }
inline int task_info(int, int, task_info_t, mach_msg_type_number_t*) { return KERN_SUCCESS + 1; }
