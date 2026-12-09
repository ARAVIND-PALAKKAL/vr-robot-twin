# Assets/Plugins

`RobotTwin.Core.dll` belongs here, but it is a **build output** and is not
checked in. Produce it from the repository root with:

```
make unity-plugin
```

That runs `dotnet publish` on `src/RobotTwin.Core` and copies the assembly
here. The scripts under `Assets/Scripts/Runtime` will not compile until it
exists.

The alternative — symlinking or copying the `.cs` files into `Assets/` — was
rejected deliberately. Unity would then compile Core against its own Mono
profile, which silently changes which language features and BCL surface are
available, so the code that passes the 50 unit tests under .NET 8 would not be
the code that runs in the headset.
