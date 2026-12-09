// `init` accessors are a C# 9 feature, but the compiler emits a reference to
// System.Runtime.CompilerServices.IsExternalInit, which netstandard2.1 does
// not define. Declaring it here is the standard shim and avoids taking a
// NuGet dependency for one empty class. Unity needs this; .NET 5+ already
// has it, hence the guard.
#if !NET5_0_OR_GREATER
namespace System.Runtime.CompilerServices
{
    using System.ComponentModel;

    [EditorBrowsable(EditorBrowsableState.Never)]
    internal static class IsExternalInit { }
}
#endif
