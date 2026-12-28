using System;
using System.ComponentModel;
using System.Numerics;
using System.Runtime.CompilerServices;
using Godot.NativeInterop;

namespace Godot.Bridge;

#nullable enable

/// <summary>
/// Finds the position of a name in a list of them, without comparing it with each one.
/// Used by the generated code of the classes that have lots of methods. Do not use this class.
/// </summary>
[EditorBrowsable(EditorBrowsableState.Never)]
public sealed class StringNameLookup
{
    private struct Entry
    {
        public IntPtr Name;
        public int Index;
    }

    // Keeps the names alive, equal names always have the same address while they are.
    private readonly StringName[] _names;

    // The size is a power of 2, and at most half of the entries are used.
    private readonly Entry[] _entries;
    private readonly int _shift;

    /// <summary>
    /// Constructs a lookup for the given names, which must be different and not empty.
    /// </summary>
    /// <param name="names">The names to find.</param>
    public StringNameLookup(StringName[] names)
    {
        _names = names;

        int bits = BitOperations.Log2((uint)Math.Max(names.Length, 1)) + 2;
        _shift = 64 - bits;
        _entries = new Entry[1 << bits];

        for (int i = 0; i < names.Length; i++)
        {
            IntPtr name = names[i].NativeValue.DangerousSelfRef.GetAddress();
            int position = GetPosition(name);
            while (_entries[position].Name != IntPtr.Zero)
            {
                position = (position + 1) & (_entries.Length - 1);
            }

            _entries[position] = new Entry { Name = name, Index = i };
        }
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private int GetPosition(IntPtr name) => (int)(((ulong)name * 0x9E3779B97F4A7C15) >> _shift);

    /// <summary>
    /// Returns the index of the given name in the list, or -1 if it isn't one of them.
    /// </summary>
    /// <param name="name">The name to find.</param>
    /// <returns>The index of the name.</returns>
    public int IndexOf(in godot_string_name name)
    {
        IntPtr address = name.GetAddress();
        Entry[] entries = _entries;
        int position = GetPosition(address);
        while (true)
        {
            ref readonly Entry entry = ref entries[position];
            if (entry.Name == IntPtr.Zero)
            {
                return -1;
            }

            if (entry.Name == address)
            {
                return entry.Index;
            }

            position = (position + 1) & (entries.Length - 1);
        }
    }
}
