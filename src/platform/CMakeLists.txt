# What differs between the operating systems and processors, behind one
# interface (specs/constitution.md, section 2). Without Qt.
femapp_add_module(platform
    SOURCES
        cpu_features.cpp
        system_memory.cpp)
