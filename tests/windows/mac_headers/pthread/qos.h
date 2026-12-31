#pragma once
enum qos_class_t { QOS_CLASS_UNSPECIFIED, QOS_CLASS_BACKGROUND, QOS_CLASS_UTILITY, QOS_CLASS_DEFAULT, QOS_CLASS_USER_INITIATED, QOS_CLASS_USER_INTERACTIVE };
inline qos_class_t qos_class_self() { return QOS_CLASS_UNSPECIFIED; }
inline int pthread_set_qos_class_self_np(qos_class_t, int) { return 0; }
