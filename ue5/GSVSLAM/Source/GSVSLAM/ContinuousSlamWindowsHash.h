#pragma once
// Windows system cryptography only; no embedded third-party hash implementation.
#include <cstddef>
#if defined(_WIN32)
#if defined(UE_BUILD_SHIPPING)
#include "Windows/WindowsHWrapper.h"
#else
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#endif
#include <bcrypt.h>
#endif

namespace ContinuousSlam {
inline bool WindowsSHA256(const void* data,std::size_t size,unsigned char* output) {
#if defined(_WIN32)
    if (!output || (!data && size)) return false;
    BCRYPT_ALG_HANDLE algorithm=nullptr;
    BCRYPT_HASH_HANDLE hash=nullptr;
    if (BCryptOpenAlgorithmProvider(&algorithm,BCRYPT_SHA256_ALGORITHM,nullptr,0)<0) return false;
    // Windows 7+ lets BCrypt own its hash object allocation (null object/zero size).
    bool good=BCryptCreateHash(algorithm,&hash,nullptr,0,nullptr,0,0)>=0;
    const unsigned char* bytes=static_cast<const unsigned char*>(data);
    while (good && size) {
        const ULONG count=static_cast<ULONG>(size>65536?65536:size);
        good=BCryptHashData(hash,const_cast<PUCHAR>(bytes),count,0)>=0;
        bytes+=count; size-=count;
    }
    if (good) good=BCryptFinishHash(hash,output,32,0)>=0;
    if (hash && BCryptDestroyHash(hash)<0) good=false;
    if (BCryptCloseAlgorithmProvider(algorithm,0)<0) good=false;
    return good;
#else
    return false;
#endif
}
}
