
#ifndef __VERDATA_H
#define __VERDATA_H

#ifdef FW_TEST
    #define FW_VERSION_MAJOR   0
    #define FW_VERSION_MINOR   0
    #define FW_VERSION_BUILD   0
    #define FW_VERSION_RC      'T'

    #define FW_TIME_HOUR       0
    #define FW_TIME_MINUTES    0
    #define FW_TIME_SECONDS    0

    #define FW_DATE_DAY        0
    #define FW_DATE_MONTH      0
    #define FW_DATE_YEAR       0
#endif

#ifdef FW_DEBUG
    #define FW_VERSION_MAJOR   0
    #define FW_VERSION_MINOR   0
    #define FW_VERSION_BUILD   210
    #define FW_VERSION_RC      'D'

    #define FW_TIME_HOUR       23
    #define FW_TIME_MINUTES    9
    #define FW_TIME_SECONDS    53

    #define FW_DATE_DAY        29
    #define FW_DATE_MONTH      5
    #define FW_DATE_YEAR       2026
#endif

#ifdef FW_PRE_RELEASE
    #define FW_VERSION_MAJOR   0
    #define FW_VERSION_MINOR   0
    #define FW_VERSION_BUILD   0
    #define FW_VERSION_RC      'P'

    #define FW_TIME_HOUR       0
    #define FW_TIME_MINUTES    0
    #define FW_TIME_SECONDS    0

    #define FW_DATE_DAY        0
    #define FW_DATE_MONTH      0
    #define FW_DATE_YEAR       0
#endif

#ifdef FW_RELEASE
    #define FW_VERSION_MAJOR   0
    #define FW_VERSION_MINOR   0
    #define FW_VERSION_BUILD   20
    #define FW_VERSION_RC      'R'

    #define FW_TIME_HOUR       22
    #define FW_TIME_MINUTES    49
    #define FW_TIME_SECONDS    35

    #define FW_DATE_DAY        29
    #define FW_DATE_MONTH      5
    #define FW_DATE_YEAR       2026
#endif

#endif

