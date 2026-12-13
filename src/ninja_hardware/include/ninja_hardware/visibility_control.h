#ifndef NINJA_HARDWARE__VISIBILITY_CONTROL_H_
#define NINJA_HARDWARE__VISIBILITY_CONTROL_H_

// This logic was borrowed (then namespaced) from the examples on the gcc wiki:
//     https://gcc.gnu.org/wiki/Visibility

#if defined _WIN32 || defined __CYGWIN__
  #ifdef __GNUC__
    #define NINJA_HARDWARE_EXPORT __attribute__ ((dllexport))
    #define NINJA_HARDWARE_IMPORT __attribute__ ((dllimport))
  #else
    #define NINJA_HARDWARE_EXPORT __declspec(dllexport)
    #define NINJA_HARDWARE_IMPORT __declspec(dllimport)
  #endif
  #ifdef NINJA_HARDWARE_BUILDING_LIBRARY
    #define NINJA_HARDWARE_PUBLIC NINJA_HARDWARE_EXPORT
  #else
    #define NINJA_HARDWARE_PUBLIC NINJA_HARDWARE_IMPORT
  #endif
  #define NINJA_HARDWARE_PUBLIC_TYPE NINJA_HARDWARE_PUBLIC
  #define NINJA_HARDWARE_LOCAL
#else
  #define NINJA_HARDWARE_EXPORT __attribute__ ((visibility("default")))
  #define NINJA_HARDWARE_IMPORT
  #if __GNUC__ >= 4
    #define NINJA_HARDWARE_PUBLIC __attribute__ ((visibility("default")))
    #define NINJA_HARDWARE_LOCAL  __attribute__ ((visibility("hidden")))
  #else
    #define NINJA_HARDWARE_PUBLIC
    #define NINJA_HARDWARE_LOCAL
  #endif
  #define NINJA_HARDWARE_PUBLIC_TYPE
#endif

#endif  // NINJA_HARDWARE__VISIBILITY_CONTROL_H_
