using System;
using System.Threading;

#nullable enable

namespace Godot
{
    /// <summary>
    /// Remembers the values that strings were converted to. It has a fixed size, newer strings replace older ones.
    /// </summary>
    internal sealed class StringConversionCache<T> where T : class
    {
        private const int Size = 1024;
        private const int MaxLength = 128;

        private sealed class Entry
        {
            public readonly string Text;
            public readonly T Value;

            public Entry(string text, T value)
            {
                Text = text;
                Value = value;
            }
        }

        private readonly Entry?[] _entries = new Entry?[Size];

        // The last string that wasn't found in each entry, by hash code. A string is only added the second time,
        // as strings that are used once would just keep their value alive for longer.
        private readonly int[] _missedHashCodes = new int[Size];

        private readonly Func<string, T> _convert;

        public StringConversionCache(Func<string, T> convert)
        {
            _convert = convert;
        }

        /// <summary>
        /// Returns the value for a string, or <see langword="null"/> if the caller has to convert it.
        /// The value may be shared with others.
        /// </summary>
        public T? Get(string? text)
        {
            // The values that are remembered are disposed as well when shutting down.
            if (string.IsNullOrEmpty(text) || text.Length > MaxLength || DisposablesTracker.IsShuttingDown)
                return null;

            int hashCode = text.GetHashCode();
            int index = hashCode & (Size - 1);

            Entry? entry = Volatile.Read(ref _entries[index]);
            if (entry != null && entry.Text == text)
                return entry.Value;

            if (_missedHashCodes[index] != hashCode)
            {
                _missedHashCodes[index] = hashCode;
                return null;
            }

            entry = new Entry(text, _convert(text));
            Volatile.Write(ref _entries[index], entry);
            return entry.Value;
        }
    }
}
