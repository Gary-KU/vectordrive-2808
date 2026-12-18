@{
    # GD32C103 GCC. Paths relative to this directory.
    Name = 'gimbal_foc'
    IncludeDirectories = @(
        'Config'
        'App/Inc'
        'Communication/Inc'
        'BSP/Inc'
        'Control/Inc'
        'Core/Inc'
    )
    SourceGroups = @(
        @{ Name = 'Core'; Path = 'Core/Src'; Roles = @{ Main = 'main.c'; System = 'system_gd32c103.c' } }
        @{ Name = 'App'; Path = 'App/Src'; Roles = @{ App = 'app.c' } }
        @{ Name = 'Communication'; Path = 'Communication/Src'; Roles = @{ Console = 'console.c'; CanProtocol = 'can_protocol.c'; CanService = 'can_service.c' } }
        @{ Name = 'BSP'; Path = 'BSP/Src' }
        @{ Name = 'Control'; Path = 'Control/Src'; Roles = @{ Foc = 'foc.c'; FocParameters = 'foc_parameters.c' } }
    )
    HeaderGroups = @(
        @{ Name = 'Config'; Path = 'Config' }
    )
    Startup = @{Gcc='Core/Startup/startup_gd32c103.S'}
    Linker = @{Gcc='Core/Linker/GD32C103CB.ld'}
}
