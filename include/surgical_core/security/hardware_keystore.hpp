#pragma once

#if __has_include("../detail/hardware_keystore_interface.hpp")
#include "../detail/hardware_keystore_interface.hpp"
#else
#include "../../../src/security/pkcs11/include/hardware_keystore_interface.hpp"
#endif

namespace SurgicalCore {

using Security::IHardwareKeyStore;
using Security::KeyMetadata;
using Security::KeyStoreStatus;

} // namespace SurgicalCore
