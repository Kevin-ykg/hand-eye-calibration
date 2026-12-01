using System.Windows;
using System.Windows.Controls;
using System.Windows.Input;
using System.Windows.Media;

namespace HandEyes;

// 与普通说明文字同样排版，同时保留原生的拖选、Ctrl+A、Ctrl+C 和右键复制。
public sealed class CopyText : TextBox
{
    public CopyText()
    {
        IsReadOnly = true;
        IsReadOnlyCaretVisible = false;
        IsUndoEnabled = false;
        AcceptsReturn = true;
        BorderThickness = new Thickness(0);
        Padding = new Thickness(0);
        Background = Brushes.Transparent;
        Foreground = new SolidColorBrush(Color.FromRgb(23,50,70));
        TextWrapping = TextWrapping.Wrap;
        VerticalScrollBarVisibility = ScrollBarVisibility.Disabled;
        HorizontalScrollBarVisibility = ScrollBarVisibility.Disabled;
    }

    protected override void OnPreviewMouseWheel(MouseWheelEventArgs e)
    {
        // 说明文字本身不滚动。手指或滚轮在长段落上移动时，交给右侧整页。
        for (var p = VisualTreeHelper.GetParent(this); p != null; p = VisualTreeHelper.GetParent(p))
            if (p is ScrollViewer scroll)
            {
                e.Handled = true;
                scroll.RaiseEvent(new MouseWheelEventArgs(e.MouseDevice,e.Timestamp,e.Delta)
                    { RoutedEvent = MouseWheelEvent });
                return;
            }
        base.OnPreviewMouseWheel(e);
    }
}
